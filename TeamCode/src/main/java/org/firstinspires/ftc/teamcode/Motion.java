package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.PathSegment;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.HamFollower;

public class Motion extends RobotPart {
    public Follower follower;
    private double externalTurn;
    private double f, s, t;

    private static final double SPEED_POWER = 1.0;
    private static final double CHILL_POWER = 0.9;
    private static final double TURTLE_POWER = 0.7;

    private static final double DEAD_ZONE_SIZE = 0.05;
    private static final double EXPONENT = 3.0;

    private boolean speedMode = false;
    private boolean turtleMode = false;                          // Engage turtle mode
    private static final double TURTLE_POWER_SCALE = 0.7;        // Turtle mode max speed
    private static final double INTAKE_PENALTY_SCALE = 0.2;      // Percent speed to remove when fully intaking
    private static final double INTAKE_PENALTY_THRESHOLD = 0.7;  // When intakes are running over this percent, slow down

    private boolean pollenForward = false;  // Flip the front of the robot to the pollen intake side
    private boolean nectarForward = false;  // Flip the front of the robot to the nectar intake side

    // ---- Hive auto-aim (TeleOp only) ----
    // Holding a gamepad1 launch bumper in hive mode turns the robot to face the hive; BallStopper
    // only opens the gate once isAimed(). The camera sets WHERE to point: each fresh frame's
    // bearing is added to the robot's heading at the moment that frame was captured, giving an
    // absolute field heading. The turn itself runs on the Pinpoint heading every loop, so the
    // ~100 ms old frames never steer directly (the moving camera overshot doing that).
    // Tuned from the LaunchLog aim columns. 2026-11-28 log: the robot's turn lags the command by
    // ~200 ms (Motion loop ~80 ms + swerve response), and KP 1.5 / max 0.6 oscillated +-25-32 deg
    // (~0.9 s period) and never aimed. KP 0.6 keeps a stability margin for that delay.
    private static final double AIM_KP = 0.6;            // turn power per rad of error (HamSwerve drops |t| < 0.0175, so this ignores < ~1.7 deg, inside the tolerance; stops the small wobble the 0.08 static lift caused)
    private static final double AIM_KD = 0.08;           // turn power per rad/s of turn rate (damps the swing into the target)
    private static final double AIM_MAX_TURN = 0.35;     // cap on the auto-turn power (was 0.6: ~190 deg/s swings)
    // Frames captured while turning fast give a poor target (heading samples are ~80 ms apart, so
    // the capture-time heading is off by several degrees); they keep the target alive but don't
    // move it. Accepted frames are blended in rather than replacing the target outright.
    private static final double AIM_TARGET_MAX_RATE_DPS = 60.0; // ignore frames for the target above this turn rate
    private static final double AIM_TARGET_BLEND = 0.5;  // fraction of each new measurement taken into the target (1 = no smoothing)
    private static final double AIM_TOLERANCE_DEG = 2.0; // aimed when the error is under this...
    private static final double AIM_RATE_TOLERANCE_DPS = 15.0; // ...and the robot is turning slower than this
    private static final int AIM_TARGET_TIMEOUT_MS = 750; // forget the target this long after the last fresh frame (int so LaunchLog records it)
    // Launch lanes are 2.5 in either side of center, both shooting straight forward. Holding only
    // the pollen (left) or nectar (right) bumper aims that lane at the hive: asin(offset / distance).
    // Both bumpers aim the center. Set to 0 to aim the robot center for every shot.
    // 0 since 2026-11-29: the lane correction looked too big; each lane lands 2.5 in off center,
    // well inside the cell's +-8 in.
    private static final double LANE_OFFSET_IN = 0.0;

    // Aim state, published for BallStopper and LaunchLog (other threads)
    public static final int AIM_OFF = 0;       // no launch bumper held, or flower mode
    public static final int AIM_TURNING = 1;   // auto-turning to the hive
    public static final int AIM_DRIVER = 2;    // driver is using the right stick: driver wins, not aimed
    public static final int AIM_NO_TARGET = 3; // no recent hive measurement: driver keeps rotation and aims by hand

    // Heading history, to look up the heading when a frame was captured
    private static final int HEADING_HIST = 64; // ~1.3-2 s of loops; frames are ~100-150 ms old
    private final long[] headingTimeNs = new long[HEADING_HIST];
    private final double[] headingRad = new double[HEADING_HIST];
    private int headingCount = 0;

    // Current hive target (Motion thread only)
    private int lastAimSeq = -1;
    private boolean aimTargetValid = false;
    private double aimHiveRad;        // field heading that points the robot center at the hive
    private double aimDistanceIn;     // distance to the hive at that measurement
    private long aimSeenNs;           // capture time of the latest frame with the hive in it (used or not)

    private volatile boolean aimed = false;
    private volatile int aimState = AIM_OFF;
    private volatile double aimTargetDeg = Double.NaN; // includes the lane offset
    private volatile double aimErrorDeg = Double.NaN;
    private volatile double headingDeg = Double.NaN;
    private volatile double turnRateDps = Double.NaN;
    private volatile double aimTurn = 0;

    public Motion(StandardSetupOpMode ssom){
        this.ssom = ssom;
        follower = Constants.create(ssom.hardwareMap);
        // The wheels are set straight by hand before auto (at worst facing backward)
        if (ssom instanceof AutoOpMode)
            ((HamFollower) follower).assumeStraightStart();
        externalTurn = 0;
    }
    public void setTurn(double turn) { externalTurn = turn; }

    @Override
    public void init() {
    }

    @Override
    public void start(){
        if (!ssom.ignoreGamepad) {
            follower.setPose(new Pose(0, 0, 0));
            follower.manual(0, 0, 0);
            follower.update();
            recordHeading();
        }
    }

    /**
     * Remaps input above dead zone to [0, 1] range and applies a power curve.
     */
    private double conditionInput(double rawInput) {
        if (Math.abs(rawInput) < DEAD_ZONE_SIZE) {
            return 0.0;
        }

        // Scale [DEAD_ZONE_SIZE, 1.0] -> [0.0, 1.0]
        double remapped = (Math.abs(rawInput) - DEAD_ZONE_SIZE) / (1.0 - DEAD_ZONE_SIZE);

        // Preserve sign and apply polynomial power curve
        return Math.signum(rawInput) * Math.pow(remapped, EXPONENT);
    }

    @Override
    public void loop() {
        if(!ssom.ignoreGamepad) {
            // In and out of different speed modes
            if (ssom.gamepad1.touchpadWasPressed()) {
                turtleMode = true;
                speedMode = false;
            }
            if (ssom.gamepad1.xWasPressed()) {
                turtleMode = false;
                speedMode = false;
            }
            if (ssom.gamepad1.bWasPressed()) {
                turtleMode = false;
                speedMode = true;
            }

            // Roboto Orientation
            if(ssom.gamepad1.dpadLeftWasPressed()){
                pollenForward = true;
                nectarForward = false;
            }
            if(ssom.gamepad1.dpadRightWasPressed()){
                pollenForward = false;
                nectarForward = true;
            }
            if(ssom.gamepad1.dpadUpWasPressed()){
                pollenForward = false;
                nectarForward = false;
            }
            if(ssom.gamepad1.dpadUpWasPressed()){
                pollenForward = false;
                nectarForward = false;
            }

            // Movement from joysticks (accounts for mode change)
            // Up on stick is negative but we want the robot to go forward (positive y)
            double rawForward = pollenForward ? ssom.gamepad1.left_stick_x : nectarForward ? -ssom.gamepad1.left_stick_x : -ssom.gamepad1.left_stick_y;
            // Left on stick is negative, want positive to match autonomous follower
            double rawLateral = pollenForward ? -ssom.gamepad1.left_stick_y : nectarForward ? ssom.gamepad1.left_stick_y : -ssom.gamepad1.left_stick_x;
            // Left on stick is negative but we want a positive CCW rotation)
            double rawHeading = -ssom.gamepad1.right_stick_x;

            // Scale applied to driving (turtle mode of course but also slow down when intake is humming)
            double scale;
            if(turtleMode){
                scale = TURTLE_POWER;
            }
            else if(speedMode){
                scale = SPEED_POWER;
            }
            else{
                scale = CHILL_POWER;
            }

            // Conditioning and application
            f = conditionInput(rawForward * scale);
            s = conditionInput(rawLateral * scale);
            t = conditionInput(rawHeading * scale);

            // Auto-aim may replace the rotation (translation stays with the driver) while a
            // launch bumper is held; otherwise it is idle and forgets its target.
            if (ssom.gamepad1.left_bumper || ssom.gamepad1.right_bumper)
                t = applyAim(t);
            else
                aimIdle();

            boolean inDeadzone = (f == 0.0 && s == 0.0 && t == 0.0);
            if (inDeadzone)
                follower.manual(0, 0, 0);
            else
                follower.manual(f, s, t);
            follower.update();
            // Required by auto-aim: camera frames are ~100-150 ms old, and headingAt() looks up
            // the heading at capture time here. Without it the aim uses the start heading and
            // turns away from the hive.
            recordHeading();
        }
    }

    // ---- Auto-aim ----

    /** True while auto-aim has the robot on the hive (within tolerance and nearly still). */
    public boolean isAimed() { return aimed; }

    /**
     * Whether a hive shot may fire as far as aiming goes: aimed, or no hive target at all (tags
     * blocked or not in view), in which case the driver aims by hand and the shot fires on the
     * flywheel alone, as before the turret came off. While a target is known, it waits for aim.
     */
    public boolean aimAllowsLaunch() { return aimed || aimState == AIM_NO_TARGET; }

    /**
     * Picks up new hive measurements, then, while a gamepad1 launch bumper is held in hive mode,
     * returns the auto-turn power instead of the driver's. Returns driverTurn unchanged otherwise.
     */
    private double applyAim(double driverTurn) {
        long now = System.nanoTime();
        boolean hiveMode = ssom.launcher != null && !ssom.launcher.isFlowerMode();
        updateAimTarget(now, hiveMode);

        double heading = follower.pose().heading();
        double rate = follower.velocity().omega; // rad/s, CCW positive (same sense as heading)
        headingDeg = Math.toDegrees(heading);
        turnRateDps = Math.toDegrees(rate);

        boolean pollen = ssom.gamepad1.left_bumper;
        boolean nectar = ssom.gamepad1.right_bumper;
        if (!(pollen || nectar) || !hiveMode) {
            publishAim(AIM_OFF, false, Double.NaN, Double.NaN, 0);
            return driverTurn;
        }
        if (!aimTargetValid) {
            publishAim(AIM_NO_TARGET, false, Double.NaN, Double.NaN, 0);
            return driverTurn;
        }

        // Lane offset: pollen sits left of center, so the robot turns clockwise (heading down)
        // to put the pollen lane on the hive; nectar the opposite. Both bumpers: center.
        double laneRad = 0;
        if (LANE_OFFSET_IN > 0 && pollen != nectar && aimDistanceIn > LANE_OFFSET_IN) {
            double offset = Math.asin(LANE_OFFSET_IN / aimDistanceIn);
            laneRad = pollen ? -offset : offset;
        }
        double target = wrap(aimHiveRad + laneRad);
        double error = wrap(target - heading);

        if (driverTurn != 0.0) {
            publishAim(AIM_DRIVER, false, target, error, 0);
            return driverTurn;
        }

        double turn = Range.clip(AIM_KP * error - AIM_KD * rate, -AIM_MAX_TURN, AIM_MAX_TURN);
        boolean onTarget = Math.abs(Math.toDegrees(error)) < AIM_TOLERANCE_DEG
                && Math.abs(Math.toDegrees(rate)) < AIM_RATE_TOLERANCE_DPS;
        publishAim(AIM_TURNING, onTarget, target, error, turn);
        return turn;
    }

    /**
     * No launch bumper held: drop the target so the next press starts fresh instead of blending
     * new frames into a target from the last shot. Forgetting the seq lets the next press reuse
     * the latest frame right away (updateAimTarget still expires it if it is too old).
     */
    private void aimIdle() {
        aimTargetValid = false;
        lastAimSeq = -1;
        publishAim(AIM_OFF, false, Double.NaN, Double.NaN, 0);
    }

    /** Turns each new Eye measurement into an absolute hive heading; expires stale targets. */
    private void updateAimTarget(long now, boolean hiveMode) {
        if (!hiveMode || ssom.eye == null) {
            aimTargetValid = false;
            return;
        }
        Eye.AimMeasurement m = ssom.eye.getAimMeasurement();
        if (m != null && m.seq != lastAimSeq) {
            lastAimSeq = m.seq;
            double headingAtCapture = headingAt(m.captureNs);
            boolean turningFast = Math.abs(Math.toDegrees(follower.velocity().omega)) > AIM_TARGET_MAX_RATE_DPS;
            if (!Double.isNaN(headingAtCapture)) {
                if (aimTargetValid && turningFast) {
                    // Hive still in view: keep the target alive, but don't move it
                    aimSeenNs = m.captureNs;
                } else {
                    // Positive bearing = hive to the right (clockwise); Pedro heading is CCW positive
                    double measured = wrap(headingAtCapture - Math.toRadians(m.bearingDeg));
                    aimHiveRad = aimTargetValid
                            ? wrap(aimHiveRad + AIM_TARGET_BLEND * wrap(measured - aimHiveRad))
                            : measured;
                    aimDistanceIn = m.distanceIn;
                    aimSeenNs = m.captureNs;
                    aimTargetValid = true;
                }
            }
        }
        if (aimTargetValid && now - aimSeenNs > AIM_TARGET_TIMEOUT_MS * 1_000_000L)
            aimTargetValid = false;
    }

    private void publishAim(int state, boolean onTarget, double targetRad, double errorRad, double turn) {
        aimState = state;
        aimed = onTarget;
        aimTargetDeg = Math.toDegrees(targetRad);
        aimErrorDeg = Math.toDegrees(errorRad);
        aimTurn = turn;
    }

    private void recordHeading() {
        int i = headingCount % HEADING_HIST;
        headingTimeNs[i] = System.nanoTime();
        headingRad[i] = follower.pose().heading();
        headingCount++;
    }

    /** Heading at timeNs, interpolated from the history; NaN if older than the history. */
    private double headingAt(long timeNs) {
        int n = Math.min(headingCount, HEADING_HIST);
        for (int k = 0; k < n; k++) {
            int i = (headingCount - 1 - k) % HEADING_HIST;
            if (headingTimeNs[i] <= timeNs) {
                if (k == 0) return headingRad[i]; // newer than the newest sample
                int j = (headingCount - k) % HEADING_HIST; // the next newer sample
                double frac = (double) (timeNs - headingTimeNs[i]) / (headingTimeNs[j] - headingTimeNs[i]);
                return wrap(headingRad[i] + frac * wrap(headingRad[j] - headingRad[i]));
            }
        }
        return Double.NaN;
    }

    /** Angle wrapped to [-pi, pi). */
    private static double wrap(double a) {
        a = (a + Math.PI) % (2 * Math.PI);
        if (a < 0) a += 2 * Math.PI;
        return a - Math.PI;
    }

    // ---- Logging getters (LaunchLog, launcher thread) ----
    public int getAimState() { return aimState; }
    public double getAimTargetDeg() { return aimTargetDeg; }
    public double getAimErrorDeg() { return aimErrorDeg; }
    public double getHeadingDeg() { return headingDeg; }
    public double getTurnRateDps() { return turnRateDps; }
    public double getAimTurn() { return aimTurn; }

    public void stop() {
        follower.manual(0,0,0);
        follower.update();
    }

    @Override
    public void getTelemetry(Telemetry telemetry) {
        if((DEBUG & 1) !=0) {
            Pose pose = follower.localizer.pose();
            PathSegment segment = follower.currentSegment();
            Pose targetPose = (segment == null) ? null : follower.currentSegment().endPose();

            if(pose != null) {
                telemetry.addData("f", f);
                telemetry.addData("s", s);
                telemetry.addData("t", t);
                if(pose != null) {
                    telemetry.addData("X", pose.x());
                    telemetry.addData("Y", pose.y());
                    telemetry.addData("H", Math.toDegrees(pose.heading()));
                }
                if(targetPose != null) {
                    telemetry.addData("TX", targetPose.x());
                    telemetry.addData("TY", targetPose.y());
                    telemetry.addData("TH", Math.toDegrees(targetPose.heading()));
                }
            }
        }
        // Shown with the launcher group (16) since it's part of launching
        if ((DEBUG & 16) != 0) {
            String[] states = {"off", "turning", "driver", "no target"};
            telemetry.addData("Aim", states[aimState] + (aimed ? " - AIMED" : ""));
            telemetry.addData("AimErrDeg", aimErrorDeg);
        }
    }
}

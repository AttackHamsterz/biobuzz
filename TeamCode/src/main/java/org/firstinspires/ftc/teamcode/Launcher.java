package org.firstinspires.ftc.teamcode;

import java.util.List;
import java.util.ArrayList;

// TURRET (removed from robot 2026-11; restore these with the turret code below)
// import com.pedropathing.controllers.Controller;
// import com.pedropathing.controllers.PiecewiseController;
// import com.pedropathing.utils.Utils;
// import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Launcher extends RobotPart{
    private static final double TPR = 28.0;
    private static final double MIN_RPM = 0.0;
    private static final double MAX_RPM = 6000.0;
    private static final double CLOSE_ENOUGH_RPM = 200;
    private static final double IDLE_RPM = 0;
    private static final double MIN_LAUNCH_VALUE_RPM = 500;
    private static final double DEFAULT_FLOWER_RPM = 2000;
    private static final double DELTA_FLOWER_RPM = 100;
    // TURRET: flower-mode turret angle
    // private static final double DEFAULT_FLOWER_ANGLE = 5;
    // private static final double DELTA_FLOWER_ANGLE = 1;
    private static final double TPS_TO_RPM = 60.0 / TPR;
    private static final double RPM_TO_TPS = TPR / 60.0;
    private double MIN_THRESHOLD_DISTANCE = 0.5;
    private double MAX_THRESHOLD_DISTANCE = 2.75;

    // These are the launcher motor PIDF values
    private static final double kP = 40.0;//50.0;
    private static final double kI = 0.5;//1.0;
    private static final double kD = 2.0;//0.0;
    private static final double kF = 32767.0 / (MAX_RPM * RPM_TO_TPS);

    // Slew rate: max RPM change per loop tick (~100ms).
    // 1500 RPM/tick means 0→4000 RPM ramps over ~270ms (roughly 3 ticks).
    // This limits inrush current while keeping spin-up fast enough for gameplay.
    private static final double SLEW_UP_RPM_PER_TICK = 1500.0;

    private final DcMotorEx dummyMotor;
    private final DcMotorEx launchMotor;
    private volatile double targetVelocityRPM;  // What callers request
    private double interimVelocityRPM;           // Slewed value actually sent to motor
    private double currentVelocityRPM;
    private boolean isLaunchable;
    private TargetMode target;

    private ArrayList<RPMEntry> distanceRPM;
    private ArrayList<RPMEntry> velocityRPM;

    // TURRET (removed from robot 2026-11; launcher now fixed, shooting straight out the front).
    // Everything marked TURRET is commented out, not deleted, so it can come back.
    // FOR AUDREY
    // These variables capture turret rotation (PID in degrees of error)
    // private static final double TURN_P = 0.01;  // Scales deg error to power
    // private static final double TURN_Small_P = 0.01;  // Scales deg error to power
    // private static final double TURN_Small_I = 0.005; // Converge on final angle
    // private static final double TURN_Small_D = 0.0;   // Dampen oscillations
    // private static final double TURN_Small_F = 0.0;   // Power to overcome friction (0.125)
    // private static final double CLOSE_ENOUGH_DEGREES = 1.0; //  A degree seems close enough
    // private static final double TURN_PID_ZONE_DEGREES = 10.0; // PID below this error, P-only above
    // private static final double ENCODER_TICS_PER_REV = 4000.0;
    // private static final double ENCODER_GEAR_RATIO = 6.75; // Small pulley 20 teeth, large pulley 135 teeth
    // private static final double ELC_SCALE_FACTOR = 1.0 / (ENCODER_TICS_PER_REV * ENCODER_GEAR_RATIO);
    // private final CRServo launchServo;
    // private final PiecewiseController launchServoController; // PID uses degrees (tune PIDF for degree error)
    // private double launchAngleDegrees;
    // private double flowerAngle = DEFAULT_FLOWER_ANGLE;

    private LaunchLog log;
    // TURRET: logging only, what the turret controller saw and did last loop (see LaunchLog)
    // private double turretActualDeg;
    // private double turretErrorDeg;
    // private double turretPower;
    // private boolean turretInBand;
    // private boolean turretPidActive = false; // PID piece was used last loop (see updateLaunchAngle)

    // Enumerations and definitions
    public enum TargetMode {
        HIVE(0),    // Shoot at the hive
        FLOWER(1),       // Shoot at the flower
        NONE(3);            // No mode, do nothing

        private final int value;
        TargetMode(int value){
            this.value = value;
        }
    }
    private class RPMEntry{
        public double value;
        public double rpm;
        public RPMEntry(double value, double rpm){
            this.value = value;
            this.rpm = rpm;
        }
    };

    // RPM calculations
    private double currentRPM;
    private double flowerRPM;
    private double nectarRPM = 3350;    // used when the camera hasn't seen the hive this hold
    private double pollenRPM = 3250;
    private double nectarTrim = 0;      // driver's A/Y adjustment, added to the table or fixed RPM
    private double pollenTrim = 0;

    // TeleOp hive shots: {HiveDist in inches, target RPM}, nearest first. Straight line between
    // points; past either end, that end's RPM. Add a row to add a tested distance.
    private static final double[][] POLLEN_TABLE = {{17.8, 3050}, {34.3, 3350}};
    private static final double[][] NECTAR_TABLE = {{19.2, 3400}, {22.8, 3475}, {33.8, 3600}};
    // {nearest, farthest} inches auto-drive leaves alone. 2027-01-01 tests: pollen made 14/15 from
    // 20-22 in but 5/16 from 31-35; nectar's best was 23 in. Backing up rolls 1-2 in past its stop, so 17 ends at 18-19.
    private static final double[] POLLEN_ZONE = {17, 28};
    private static final double[] NECTAR_ZONE = {17, 28};
    private static final int SHOT_MAX_AGE_MS = 750;       // ignore camera readings older than this
    private static final double SHOT_MAX_JUMP_IN = 8.0;   // bigger jumps are likely the other cell's tags...
    private static final int SHOT_JUMP_HOLD_MS = 500;     // ...so ignore them unless they last this long
    private volatile double shotDistanceIn = Double.NaN;  // distance used for the RPM, NaN = none yet
    private long shotSeenNs;

    public Launcher(StandardSetupOpMode ssom){
        this.ssom = ssom;
        target = TargetMode.HIVE;
        dummyMotor = ssom.hardwareMap.get(DcMotorEx.class, "pollenIntake");
        launchMotor = ssom.hardwareMap.get(DcMotorEx.class, "launchMotor");
        // TURRET: launchServo = ssom.hardwareMap.get(CRServo.class, "launchServo");

        //Default to launchable until distance is outside the range.
        isLaunchable = true;

        // Dummy motor had our turret servo encoder
        // KEEP these even with the turret gone: this port's motor is the pollen intake, and
        // Intake.java never sets its mode. RUN_WITHOUT_ENCODER stops the hub from speed-controlling
        // the intake off this encoder port, which slowed or reversed the track (old stutter bug).
        dummyMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        dummyMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        // Setup PID and motor
        launchMotor.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        launchMotor.setDirection(DcMotorEx.Direction.REVERSE);
        launchMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        launchMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        // TURRET: Setup launch servo and digital encoder
        // launchServoController = Controller.piecewise(Controller.pid(TURN_Small_P, TURN_Small_I, TURN_Small_D));
        // if(TURN_Small_F != 0)
        //     launchServoController.plus(Controller.proportionalFeedforward(TURN_Small_F));
        // launchServoController.put(TURN_PID_ZONE_DEGREES, Controller.proportional(TURN_P));
        // launchAngleDegrees = 0;

        // Initial Motor speeds
        targetVelocityRPM = IDLE_RPM;
        interimVelocityRPM = 0;
        currentVelocityRPM = 0;
        flowerRPM = DEFAULT_FLOWER_RPM;

        velocityRPM = new ArrayList<>(List.of(
                new RPMEntry(-50,-1500),
                new RPMEntry(-40,-1200),
                new RPMEntry(-20,-500),
                new RPMEntry(0,0),
                new RPMEntry(20,500),
                new RPMEntry(40,1200),
                new RPMEntry(50,1500)
        ));

        // Table of distances in meters to RPM
        distanceRPM = new ArrayList<>(List.of(
                new RPMEntry(1.0, 3000),
                new RPMEntry(2.00, 3300),
                new RPMEntry(3.00, 3500)
        ));
    }

    // TURRET: angle read/set and the turret controller
    // public double getLaunchAngleDegrees(){
    //     return (((((double)dummyMotor.getCurrentPosition() * ELC_SCALE_FACTOR) % 1.0) + 1.0) % 1.0) * 360.0;
    // }
    // public void setLaunchAngleDegrees(double launchAngleDegrees){
    //     this.launchAngleDegrees = (launchAngleDegrees % 360 + 360) % 360;
    // }
    // public void setLaunchAngleRadians(double launchAngleRadians) {
    //     setLaunchAngleDegrees(Math.toDegrees(launchAngleRadians));
    // }
    // private void updateLaunchAngle(){
    //     // Convert hardware angle to radians and normalize
    //     double actualDeg = getLaunchAngleDegrees();
    //     double desiredDeg = launchAngleDegrees;
    //     double dir = (desiredDeg > actualDeg) ? 1.0 : -1.0;
    //
    //     // Shortest-path error in radians (signed)
    //     double delta = Math.abs(actualDeg - desiredDeg);
    //     if (delta > 180.0) {
    //         delta = 360.0 - delta;
    //         dir = -dir;
    //     }
    //     turretActualDeg = actualDeg;
    //     turretErrorDeg = delta * dir;
    //     turretInBand = delta < CLOSE_ENOUGH_DEGREES;
    //     if (delta < CLOSE_ENOUGH_DEGREES) {
    //         turretPidActive = false;
    //         return;
    //     }
    //
    //     // Pedro's PID integrates error * (time since its last call). It isn't called inside the
    //     // deadband or past TURN_PID_ZONE_DEGREES (P-only there), so its first call after a gap
    //     // added seconds' worth of error at once - and the time since INIT on the very first call.
    //     // That wound-up integral kicked the turret into a swing it never recovered from. Reset
    //     // before the first PID call after a gap so the integral only builds while it's working.
    //     boolean pidZone = delta < TURN_PID_ZONE_DEGREES;
    //     if (pidZone && !turretPidActive)
    //         launchServoController.reset();
    //     turretPidActive = pidZone;
    //
    //     // Setpoint close to current so PID follows shortest path
    //     double turnPower = Utils.clamp(
    //                 launchServoController.calculate(0, delta * dir),
    //                 -1.0,
    //                 1.0);
    //     launchServo.setPower(turnPower);
    //     turretPower = turnPower;
    // }

    // ---- Logging getters (LaunchLog) ----
    // TURRET:
    // public double getTurretSetpointDeg() { return launchAngleDegrees; }
    // public double getTurretActualDeg() { return turretActualDeg; }
    // public double getTurretErrorDeg() { return turretErrorDeg; }
    // public double getTurretPower() { return turretPower; }
    // public boolean isTurretInBand() { return turretInBand; }
    // // Bulk-cached read, same bulk data the turret angle comes from
    // public double getTurretTicksPerSec() { return dummyMotor.getVelocity(); }
    public double getTargetRPM() { return targetVelocityRPM; }
    public double getInterimRPM() { return interimVelocityRPM; }
    public double getCurrentRPM() { return currentVelocityRPM; }

    /** Flush and close the launch log. Called from StandardSetupOpMode.stop(). */
    public void closeLog() {
        if (log != null) log.close();
    }

    public void idle(){
        targetVelocityRPM = isFlowerMode() ? flowerRPM : IDLE_RPM;
    }

    public void setTargetMode(TargetMode targetMode){
        target = targetMode;
    }
    public boolean isFlowerMode(){
        return target == TargetMode.FLOWER;
    }

    public void setRPMFromDistance(double distance, double extraRPM){
        setRPMFromDistance(distance, extraRPM, 0);
    }

    public void setRPMFromDistance(double distance, double extraRPM, double V) {
        // Flower mode, ignore inputs
        if (target == TargetMode.FLOWER) return;

        double rpm = 0;
        double vxrpm = 0;

        if (target == TargetMode.HIVE && (distance <= MIN_THRESHOLD_DISTANCE || distance >= MAX_THRESHOLD_DISTANCE)) {
            isLaunchable = false;
        } else {

            for (int i = 0; i < velocityRPM.size() - 1; i++) {
                if (V < velocityRPM.get(0).value)
                    vxrpm = velocityRPM.get(0).rpm;
                else if (V >= velocityRPM.get(velocityRPM.size() - 1).value)
                    vxrpm = velocityRPM.get(velocityRPM.size() - 1).rpm;
                else if (velocityRPM.get(i).value < V && V < velocityRPM.get(i + 1).value) {
                    double deltaX = velocityRPM.get(i + 1).value - velocityRPM.get(i).value;
                    double deltaRPM = velocityRPM.get(i + 1).rpm - velocityRPM.get(i).rpm;
                    vxrpm = velocityRPM.get(i).rpm + deltaRPM * ((V - velocityRPM.get(i).value) / deltaX);
                }
            }

            for (int i = 0; i < distanceRPM.size() - 1; i++) {
                if (distance < distanceRPM.get(0).value)
                    rpm = distanceRPM.get(0).rpm;
                else if (distance >= distanceRPM.get(distanceRPM.size() - 1).value)
                    rpm = distanceRPM.get(distanceRPM.size() - 1).rpm;
                else if (distanceRPM.get(i).value < distance && distance < distanceRPM.get(i + 1).value) {
                    double deltaDistance = distanceRPM.get(i + 1).value - distanceRPM.get(i).value;
                    double deltaRPM = distanceRPM.get(i + 1).rpm - distanceRPM.get(i).rpm;
                    rpm = distanceRPM.get(i).rpm + deltaRPM * ((distance - distanceRPM.get(i).value) / deltaDistance);
                }
            }
            setVelocityRPM(rpm + extraRPM + vxrpm);
        }
    }

    /** RPM for a distance from one of the tables above. */
    private static double tableRPM(double[][] table, double distanceIn) {
        if (distanceIn <= table[0][0]) return table[0][1];
        for (int i = 1; i < table.length; i++) {
            if (distanceIn <= table[i][0]) {
                double frac = (distanceIn - table[i - 1][0]) / (table[i][0] - table[i - 1][0]);
                return table[i - 1][1] + frac * (table[i][1] - table[i - 1][1]);
            }
        }
        return table[table.length - 1][1];
    }

    /** Takes the latest camera distance. If the tags drop out mid-hold, the last one is kept. */
    private void updateShotDistance() {
        Eye.AimMeasurement m = (ssom.eye == null) ? null : ssom.eye.getAimMeasurement();
        long now = System.nanoTime();
        if (m == null || now - m.captureNs > SHOT_MAX_AGE_MS * 1_000_000L) return;
        boolean jumped = Math.abs(m.distanceIn - shotDistanceIn) > SHOT_MAX_JUMP_IN; // false while NaN
        if (jumped && now - shotSeenNs < SHOT_JUMP_HOLD_MS * 1_000_000L) return;
        shotDistanceIn = m.distanceIn;
        shotSeenNs = now;
    }

    /** Table RPM for the current distance, or fixedRPM if the hive hasn't been seen this hold. */
    private double shotRPM(double[][] table, double fixedRPM) {
        updateShotDistance();
        return Double.isNaN(shotDistanceIn) ? fixedRPM : tableRPM(table, shotDistanceIn);
    }

    /** Filtered distance used for the table RPM this hold (inches), NaN = none yet. For Motion. */
    public double getShotDistanceIn() { return shotDistanceIn; }

    /** {nearest, farthest} shooting distance for the ball (inches). */
    public double[] getShotRangeIn(boolean nectar) { return nectar ? NECTAR_ZONE : POLLEN_ZONE; }

    public void setVelocityRPM(double velocityRPM) {
        if (!isFlowerMode()) {
            targetVelocityRPM = Range.clip(velocityRPM, MIN_RPM, MAX_RPM);

        }
    }

    public boolean launchReady(){
        // Check target (not slewed) RPM so we don't report ready mid-ramp
        return targetVelocityRPM > MIN_LAUNCH_VALUE_RPM && Math.abs(targetVelocityRPM - currentVelocityRPM) < CLOSE_ENOUGH_RPM;
    }

    @Override
    public void init() {

    }

    @Override
    public void start(){
        if (Logging.ON) log = new LaunchLog(ssom, "launch_" + ssom.getClass().getSimpleName());
    }

    @Override
    public void loop() {
        // TURRET: First step, make sure the launch servo is turned to the correct angle
        // if(target == TargetMode.HIVE && ssom.eye.activeTarget()){
        //     setLaunchAngleDegrees(-ssom.eye.getTargetAngleDeg());
        // }

        // Flower processing
        if(!ssom.ignoreGamepad) {
            // Shooting
            if ( ssom.gamepad1.right_bumper) {
                if(ssom.gamepad1.aWasPressed())
                    nectarTrim -= 50;
                if(ssom.gamepad1.yWasPressed())
                    nectarTrim += 50;
                ssom.launcher.setVelocityRPM(shotRPM(NECTAR_TABLE, nectarRPM) + nectarTrim);
            }
            else if (ssom.gamepad1.left_bumper) {
                if(ssom.gamepad1.aWasPressed())
                    pollenTrim -= 50;
                if(ssom.gamepad1.yWasPressed())
                    pollenTrim += 50;
                ssom.launcher.setVelocityRPM(shotRPM(POLLEN_TABLE, pollenRPM) + pollenTrim);
            }
            else {
                shotDistanceIn = Double.NaN; // next hold starts fresh
                ssom.launcher.idle();
            }

            // Switch modes
            if(ssom.gamepad2.touchpadWasPressed()){
                if(target == TargetMode.HIVE) {
                    target = TargetMode.FLOWER;
                    targetVelocityRPM = flowerRPM;
                    ssom.lifter.lift();
                    // TURRET: setLaunchAngleDegrees(-flowerAngle);
                }
                else{
                    target = TargetMode.HIVE;
                    targetVelocityRPM = IDLE_RPM;
                    ssom.lifter.drop();
                }
            }

            if(target == TargetMode.FLOWER) {
                if(ssom.gamepad2.dpadUpWasPressed()){
                    flowerRPM += DELTA_FLOWER_RPM;
                    targetVelocityRPM = flowerRPM;
                }
                if(ssom.gamepad2.dpadDownWasPressed()){
                    flowerRPM -= DELTA_FLOWER_RPM;
                    targetVelocityRPM = flowerRPM;
                }
                // TURRET: flower-mode turret angle nudges
                // if(ssom.gamepad2.dpadLeftWasPressed()){
                //     flowerAngle += DELTA_FLOWER_ANGLE;
                //     setLaunchAngleDegrees(flowerAngle);
                // }
                // if(ssom.gamepad2.dpadRightWasPressed()){
                //     flowerAngle -= DELTA_FLOWER_ANGLE;
                //     setLaunchAngleDegrees(flowerAngle);
                // }
                // if(ssom.gamepad2.leftBumperWasPressed()) {
                //     setLaunchAngleDegrees(-flowerAngle);
                // }
                // if(ssom.gamepad2.rightBumperWasPressed()) {
                //     setLaunchAngleDegrees(flowerAngle);
                // }
            }
            // TURRET: User 2 can override launch angle to get the camera aiming back on track
            // else if (Math.abs(ssom.gamepad2.left_stick_y) > 0.05 || Math.abs(ssom.gamepad2.left_stick_x) >= 0.05)
            //     setLaunchAngleDegrees(-Math.toDegrees(Math.atan2(-ssom.gamepad2.left_stick_y, -ssom.gamepad2.left_stick_x)) + 90.0);
        }
        // TURRET: updateLaunchAngle();

        // Slew interimVelocityRPM toward targetVelocityRPM
        // Ramp UP gradually to limit inrush current; ramp DOWN instantly
        if (interimVelocityRPM < targetVelocityRPM) {
            interimVelocityRPM = Math.min(targetVelocityRPM, interimVelocityRPM + SLEW_UP_RPM_PER_TICK);
        } else {
            interimVelocityRPM = targetVelocityRPM;
        }

        // Send slewed velocity to motor
        launchMotor.setVelocity(interimVelocityRPM * RPM_TO_TPS);
        currentVelocityRPM = launchMotor.getVelocity() * TPS_TO_RPM;

        // Log this loop. Guarded: an exception escaping a scheduled loop silently stops it for good.
        if (log != null) {
            try {
                log.row();
            } catch (RuntimeException ignored) {
            }
        }
    }

    @Override
    public void getTelemetry(Telemetry telemetry) {
        if((DEBUG & 16) != 0) {
            // TURRET: telemetry.addData("targetLaunchAngle", launchAngleDegrees);
            // TURRET: telemetry.addData("launchAngle", getLaunchAngleDegrees());
            telemetry.addData("ShotDist", Double.isNaN(shotDistanceIn) ? "none (fixed RPM)" : String.format("%.1f in", shotDistanceIn));
            telemetry.addData("Trim nectar / pollen", "%.0f / %.0f", nectarTrim, pollenTrim);
            telemetry.addData("launchTargetVelocityRPM", targetVelocityRPM);
            telemetry.addData("launchInterimVelocityRPM", interimVelocityRPM);
            telemetry.addData("launchCurrentVelocityRPM", currentVelocityRPM);
            telemetry.addData("Launchablility", isLaunchable ? "ITS A GO GO TIME" : "Please do not launch :(");
            telemetry.addData("LaunchMode",target);
            if (log != null) telemetry.addData("LaunchLog", log.path);
        }
    }
}
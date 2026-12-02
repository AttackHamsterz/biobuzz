package org.firstinspires.ftc.teamcode;


import androidx.annotation.NonNull;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

public class Eye extends RobotPart {
    private static final double HIVE_UP_HEIGHT = 0.85;
    // Servo position that points the camera straight out the front. Robot orientation to the hive
    // trusts this, so check it on the bench: robot square to the hive center tags, HiveBearingDeg
    // and "aim x" telemetry should read ~0. If not, nudge this by 1/350 (~0.00286) per degree.
    private static final double CAM_CENTER_POSITION = 0.5;

    // CAMERA AIM (camera now parked straight ahead at CAM_CENTER_POSITION since the turret came off 2026-11).
    // Everything marked CAMERA AIM is commented out, not deleted, so it can come back with the turret.
    // private static final double CLOSE_ENOUGH_DEGREES = 2.0; // Seems close enough
    // // Fraction of the measured error to correct per fresh measurement. The correction is now
    // // applied to where the camera pointed when the frame was captured (not the latest command),
    // // so 1.0 means "aim straight at it". Was 0.4 on the old add-to-last-command scheme.
    // private static final double FRACTIONAL_CORRECTION = 1.0;
    // // Frame age covers capture -> Control Hub. This adds the camera servo's own travel delay.
    // // 2026-11-27 log: commands showed up in the camera's error ~110-150 ms later, frames ~108 ms old.
    // private static final double CAM_SERVO_LAG_MS = 25.0;
    // private static final double CAM_LIMIT_DEG = 175.0; // servo travel each way (see calcPowerFromAngle)

    //private final Servo camServo;
    private final Limelight3A limelight;
    private final Mode mode;

    private Position hiveResult;
    private Position aimResult;

    private boolean activeTarget = false;
    private boolean flowerHiveUp = false; // Game starts with non flower hive up
    // CAMERA AIM:
    // private double currentCamAngleDeg;
    // private double targetCamAngleDeg;

    // Logging only (read by LaunchLog from the launcher thread)
    // With the camera parked straight ahead, this is the hive's bearing off the robot's nose (deg)
    private volatile double lastDegreeToTurn;
    // CAMERA AIM: private volatile boolean lastCamMoved;
    private volatile boolean lastFrameNew;
    private volatile double lastFrameAgeMs = Double.NaN;
    private volatile int frameCount;
    private double prevFrameTs = -1;
    private volatile boolean lastFresh;
    private volatile int lastAimId = -1;
    private volatile int lastAimTags;
    private volatile int lastCenterSeen;
    // CAMERA AIM: private volatile double lastCamAtCaptureDeg = Double.NaN;

    // Last aim measurement acted on; Limelight often republishes the same one
    private double prevAimX = Double.NaN;
    private double prevAimY = Double.NaN;

    /**
     * One fresh hive measurement, for Motion's auto-aim (read from the Motion thread).
     * bearingDeg: hive center off the robot's nose, positive = hive to the RIGHT (clockwise),
     * the same sign the camera/turret aiming used. captureNs: System.nanoTime() when the frame
     * was captured (fetch time minus the frame's age). distanceIn: floor-plane distance to the
     * aim point (for the lane offsets). seq changes with every new measurement.
     */
    public static final class AimMeasurement {
        public final double bearingDeg;
        public final double distanceIn;
        public final long captureNs;
        public final int seq;

        AimMeasurement(double bearingDeg, double distanceIn, long captureNs, int seq) {
            this.bearingDeg = bearingDeg;
            this.distanceIn = distanceIn;
            this.captureNs = captureNs;
            this.seq = seq;
        }
    }
    private volatile AimMeasurement aimMeasurement = null;
    private int aimSeq = 0;

    // CAMERA AIM: Recent camera commands (time, angle), to look up where the camera pointed at frame capture
    // private static final int CMD_HIST = 32;
    // private final long[] cmdTimeMs = new long[CMD_HIST];
    // private final double[] cmdAngleDeg = new double[CMD_HIST];
    // private int cmdCount = 0;
    public enum Mode {
        LOCATE_POLLEN(0),    // Locating the pollen
        FIND_HIVE(1),       // Finding the fiducials
        NONE(3);            // No mode, do nothing

        private final int value;
        Mode(int value){
            this.value = value;
        }
    }

    @NonNull
    public String toString()
    {
        String output;
        int value = 0;
        switch(value){
            case 0:
                output = "Locate Pollen Mode";
                break;
            case 1:
                output = "Find Hive Mode";
                break;
            case 2:
            default:
                output = "No Mode";
                break;
        };
        return output;
    }

    public Eye(StandardSetupOpMode ssom) {
        this.ssom = ssom;
        this.mode = Mode.FIND_HIVE;

        // Setup camera servo
        //camServo = ssom.hardwareMap.get(Servo.class, "camServo");
        //camServo.setDirection(Servo.Direction.FORWARD);

        // Setup limelight
        limelight = ssom.hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100); // This sets how often we ask Limelight for data

            /* Table of distances for in/s to angle degrees
            deltaAim = new ArrayList<>(List.of(
                    new VelocityAngleEntry(-50.0, 50.0),
                    new VelocityAngleEntry(-15.0, 15.0),
                    new VelocityAngleEntry(-5.0, 10.0),
                    new VelocityAngleEntry(0, 0),
                    new VelocityAngleEntry(5.0, -10.0),
                    new VelocityAngleEntry(15.0, -15.0),
                    new VelocityAngleEntry(50.0, -45.0)
            ));
            */
    }

    @Override
    public void init() {
        // Park the camera straight ahead (it no longer moves). This is the only camServo command.
        //camServo.setPosition(CAM_CENTER_POSITION);
        // CAMERA AIM:
        // currentCamAngleDeg = 0;
        // targetCamAngleDeg = 0;
    }

    @Override
    public void start() {
        // This tells Limelight to start looking!
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    @Override
    public void loop() {
        // Sanity
        if (limelight == null) {
            ssom.telemetry.addLine("No Limelight!");
            ssom.telemetry.update();
            return;
        }
        if (mode == Mode.FIND_HIVE) {
            // Get results and latest servo position closest to results fetch
            LLResult resultInUse = limelight.getLatestResult();
            long fetchNs = System.nanoTime(); // the frame's age is measured from here
            // CAMERA AIM: currentCamAngleDeg = calcAngleFromPower(camServo.getPosition());
            double degreeToTurn = 0;

            // Logging only: is this a new frame, and how old is it
            if (resultInUse != null) {
                double ts = resultInUse.getTimestamp();
                lastFrameNew = ts != prevFrameTs;
                if (lastFrameNew) frameCount++;
                prevFrameTs = ts;
                lastFrameAgeMs = resultInUse.getStaleness()
                        + resultInUse.getCaptureLatency() + resultInUse.getTargetingLatency();
            } else {
                lastFrameNew = false;
                lastFrameAgeMs = Double.NaN;
            }

            boolean foundHiveState = false;
            boolean foundAimPoint = false;
            int aimId = -1;       // first ID of the cluster aimed at (30/34/38/42)
            int aimTags = 0;      // how many of its tags were averaged into the aim point
            int centerSeen = 0;   // logging only
            hiveResult = null;
            aimResult = null;

            if (resultInUse != null) {
                // We are looking for two things: which hive is up (first hive tag found),
                // and the aim point (our cell's cluster center, from all its visible tags)

                List<LLResultTypes.FiducialResult> fiducials = resultInUse.getFiducialResults();
                if (fiducials != null) {
                    if (ssom.color == StandardSetupOpMode.COLOR.BLUE) {
                        // Pipeline should sort them closest to furthest
                        for (LLResultTypes.FiducialResult fiducial : fiducials) {
                            int id = fiducial.getFiducialId();
                            if (!foundHiveState) {
                                // flowerBlueFiducials = Arrays.asList(38,39,40,41);
                                if (id >= 38 && id <= 41) {
                                    hiveResult = fiducial.getTargetPoseRobotSpace().getPosition();
                                    if (hiveResult.z >= HIVE_UP_HEIGHT) {
                                        flowerHiveUp = true;
                                    } else {
                                        flowerHiveUp = false;
                                    }
                                    foundHiveState = true;
                                }
                                // nonFlowerBlueFiducials = Arrays.asList(42,43,44,45);
                                else if (id >= 42 && id <= 45) {
                                    hiveResult = fiducial.getTargetPoseRobotSpace().getPosition();
                                    if (hiveResult.z >= HIVE_UP_HEIGHT) {
                                        flowerHiveUp = false;
                                    } else {
                                        flowerHiveUp = true;
                                    }
                                    foundHiveState = true;
                                }
                            }
                            if (foundHiveState)
                                break;
                        }
                    } else {
                        for (LLResultTypes.FiducialResult fiducial : fiducials) {
                            int id = fiducial.getFiducialId();
                            if (!foundHiveState) {
                                // flowerRedFiducials = Arrays.asList(33,32,31,30);
                                if (id >= 30 && id <= 33) {
                                    hiveResult = fiducial.getTargetPoseRobotSpace().getPosition();
                                    if (hiveResult.z >= HIVE_UP_HEIGHT) {
                                        flowerHiveUp = true;
                                    } else {
                                        flowerHiveUp = false;
                                    }
                                    foundHiveState = true;
                                }
                                // nonFlowerRedFiducials = Arrays.asList(34,35,36,37);
                                else if (id >= 34 && id <= 37) {
                                    hiveResult = fiducial.getTargetPoseRobotSpace().getPosition();
                                    if (hiveResult.z >= HIVE_UP_HEIGHT) {
                                        flowerHiveUp = false;
                                    } else {
                                        flowerHiveUp = true;
                                    }
                                    foundHiveState = true;
                                }
                            }
                            if (foundHiveState)
                                break;
                        }
                    }

                    // Aim at the center of our cell's tag cluster. Every visible tag of that
                    // cluster gives its own estimate (see clusterCenter), averaged, so a single
                    // tag is enough. Bearing: positive = hive to the RIGHT (robot space x right,
                    // y forward; same as the old 90 - atan2(y, x), without the wrapping).
                    aimResult = clusterCenter(fiducials);
                    if (aimResult != null) {
                        foundAimPoint = true;
                        aimId = clusterBaseUsed;
                        aimTags = clusterTagsUsed;
                        degreeToTurn = Math.toDegrees(Math.atan2(aimResult.x, aimResult.y));
                    }
                    // Logging only: how many of our center tags are in view
                    for (LLResultTypes.FiducialResult fiducial : fiducials) {
                        if (isCenterTag(fiducial.getFiducialId())) centerSeen++;
                    }
                }
            }
            activeTarget = aimResult != null;
            lastAimId = foundAimPoint ? aimId : -1;
            lastAimTags = foundAimPoint ? aimTags : 0;
            lastCenterSeen = centerSeen;

            // TODO - If we didn't find an aim point, scan search
            if (!foundAimPoint) {

            }

            // Fresh measurement: a new frame whose aim point changed (Limelight often republishes
            // the same one). Kept with the camera parked - robot orientation will need it.
            lastDegreeToTurn = degreeToTurn;
            lastFresh = false;
            if (foundAimPoint && lastFrameNew
                    && (aimResult.x != prevAimX || aimResult.y != prevAimY)) {
                prevAimX = aimResult.x;
                prevAimY = aimResult.y;
                lastFresh = true;

                // Publish for Motion's auto-aim, stamped with when the frame was captured
                long ageNs = Double.isNaN(lastFrameAgeMs) ? 0 : (long) (lastFrameAgeMs * 1e6);
                double distanceIn = Math.hypot(aimResult.unit.toInches(aimResult.x),
                        aimResult.unit.toInches(aimResult.y));
                aimMeasurement = new AimMeasurement(degreeToTurn, distanceIn, fetchNs - ageNs, ++aimSeq);
            }

            // CAMERA AIM: Here we update the camera position
            // // TODO - Handle wrap around
            // // Only act on a fresh measurement: a new frame whose aim point changed. The frame is
            // // ~100 ms old, so the error is measured from where the camera pointed back then, not
            // // from the latest command. Correcting from the latest command re-applied the same
            // // error every loop until the camera's own move showed up, and it overshot.
            // long nowMs = System.currentTimeMillis();
            // boolean moveCam = false;
            // if (lastFresh) {
            //     double camAtCapture = commandedAngleAt(
            //             nowMs - (long) (lastFrameAgeMs + CAM_SERVO_LAG_MS));
            //     lastCamAtCaptureDeg = camAtCapture;
            //     double desired = Math.max(-CAM_LIMIT_DEG, Math.min(CAM_LIMIT_DEG,
            //             camAtCapture + FRACTIONAL_CORRECTION * degreeToTurn));
            //     // Inside the band, hold the target so neither camera nor turret chase frame noise
            //     if (Math.abs(desired - targetCamAngleDeg) > CLOSE_ENOUGH_DEGREES) {
            //         targetCamAngleDeg = desired;
            //         moveCam = true;
            //     }
            // }
            // if(!ssom.ignoreGamepad) {
            //     if (Math.abs(ssom.gamepad2.left_stick_y) > 0.05 || Math.abs(ssom.gamepad2.left_stick_x) >= 0.05) {
            //         targetCamAngleDeg = Math.toDegrees(Math.atan2(-ssom.gamepad2.left_stick_y, -ssom.gamepad2.left_stick_x)) - 90.0;
            //         if (targetCamAngleDeg < -180) targetCamAngleDeg += 360.0;
            //         if (targetCamAngleDeg > 180) targetCamAngleDeg -= 360.0;
            //         moveCam = true;
            //     }
            // }
            // lastCamMoved = moveCam;
            // if (moveCam) {
            //     camServo.setPosition(calcPowerFromAngle(targetCamAngleDeg));
            //     recordCommand(nowMs, targetCamAngleDeg);
            // }
        }
        else if (mode == Mode.LOCATE_POLLEN) {

        }
    }

    // Each cell carries one 4-tag cluster sticker (manual fig 9-15/9-17): red 30-33 far side,
    // 34-37 audience side; blue 38-41 audience side, 42-45 far side. As you face a cluster its IDs
    // run left to right, with tag centerlines at these offsets from the cluster center (inches).
    // The cluster is centered on the cell, so the cluster center is the aim point.
    private static final double[] TAG_OFFSET_IN = {-6.5, -2.75, 2.75, 6.5};

    // Which cluster and how many tags the last clusterCenter() used (logging)
    private int clusterBaseUsed = -1;
    private int clusterTagsUsed = 0;

    /** First ID of our alliance's cluster that holds this tag (30/34 red, 38/42 blue), or -1. */
    private int clusterBase(int id) {
        int lo = ssom.color == StandardSetupOpMode.COLOR.BLUE ? 38 : 30;
        if (id < lo || id > lo + 7) return -1;
        return id < lo + 4 ? lo : lo + 4;
    }

    /**
     * Center of our cell's tag cluster in robot space, or null if none of our tags are in view.
     * Each visible tag of the cluster is shifted by its known offset across the line of sight
     * (to the right is (y, -x) / distance), then the estimates are averaged. The shift is exact
     * head-on; 15 deg off the face it errs 0.1-0.2 in. Head-on only one of our two cells faces the
     * robot; if tags from both are visible, the one with the closest tag wins.
     */
    private Position clusterCenter(List<LLResultTypes.FiducialResult> fiducials) {
        int base = -1;
        double closest = Double.MAX_VALUE;
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            int b = clusterBase(fiducial.getFiducialId());
            if (b < 0) continue;
            Position p = fiducial.getTargetPoseRobotSpace().getPosition();
            double d = Math.hypot(p.x, p.y);
            if (d < closest) {
                closest = d;
                base = b;
            }
        }
        if (base < 0) return null;

        double sx = 0, sy = 0, sz = 0;
        int n = 0;
        Position last = null;
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            int id = fiducial.getFiducialId();
            if (clusterBase(id) != base) continue;
            Position p = fiducial.getTargetPoseRobotSpace().getPosition();
            double d = Math.hypot(p.x, p.y);
            if (d <= 0) continue;
            // Distance from this tag to the cluster center, toward the right, in p's units
            double shift = -TAG_OFFSET_IN[id - base] / p.unit.toInches(1.0);
            sx += p.x + shift * p.y / d;
            sy += p.y - shift * p.x / d;
            sz += p.z;
            n++;
            last = p;
        }
        if (n == 0) return null;
        clusterBaseUsed = base;
        clusterTagsUsed = n;
        return new Position(last.unit, sx / n, sy / n, sz / n, last.acquisitionTime);
    }

    private boolean isCenterTag(int id) {
        if (ssom.color == StandardSetupOpMode.COLOR.BLUE)
            return id == 39 || id == 40 || id == 43 || id == 44;
        return id == 31 || id == 32 || id == 35 || id == 36;
    }

    // CAMERA AIM: command history for the moving camera
    // private void recordCommand(long timeMs, double angleDeg) {
    //     int i = cmdCount % CMD_HIST;
    //     cmdTimeMs[i] = timeMs;
    //     cmdAngleDeg[i] = angleDeg;
    //     cmdCount++;
    // }
    //
    // /** The camera angle most recently commanded at or before timeMs. */
    // private double commandedAngleAt(long timeMs) {
    //     if (cmdCount == 0) return currentCamAngleDeg;
    //     int n = Math.min(cmdCount, CMD_HIST);
    //     for (int k = 1; k <= n; k++) {
    //         int i = (cmdCount - k) % CMD_HIST;
    //         if (cmdTimeMs[i] <= timeMs) return cmdAngleDeg[i];
    //     }
    //     return cmdAngleDeg[(cmdCount - n) % CMD_HIST]; // older than history: oldest known
    // }

    public boolean nonFlowerUp(){
        return !flowerHiveUp;
    }

    public boolean flowerup(){
        return flowerHiveUp;
    }

    public boolean activeTarget(){
        return activeTarget;
    }

    /** Latest fresh hive measurement, or null if none yet (see AimMeasurement). */
    public AimMeasurement getAimMeasurement() {
        return aimMeasurement;
    }

    // CAMERA AIM:
    // public double getTargetAngleDeg(){
    //     return targetCamAngleDeg;
    // }

    // ---- Logging getters (LaunchLog) ----
    // CAMERA AIM: public double getCamAngleDeg() { return currentCamAngleDeg; }
    public double getLastDegreeToTurn() { return lastDegreeToTurn; }
    // CAMERA AIM: public boolean getLastCamMoved() { return lastCamMoved; }
    public boolean getLastFrameNew() { return lastFrameNew; }
    public double getLastFrameAgeMs() { return lastFrameAgeMs; }
    public int getFrameCount() { return frameCount; }
    public Position getAimResult() { return aimResult; }
    public boolean getLastFresh() { return lastFresh; }
    // CAMERA AIM: public double getLastCamAtCaptureDeg() { return lastCamAtCaptureDeg; }
    public int getLastAimId() { return lastAimId; }
    public int getLastAimTags() { return lastAimTags; }
    public int getLastCenterSeen() { return lastCenterSeen; }

    /**
     * Given an angle in degrees we calculate the power that's applied to the camera servo.
     * 0.0 rotates 175 degrees counter clockwise, 0.5 is 0 degrees (straight ahead), 1.0 rotates
     * 175 degrees clockwise
     * @param angle degrees to rotate to
     * @return (power from 0.0 to 1.0)
     */
    public double calcPowerFromAngle(double angle){
        return 0.5 + angle * 0.00285714285; // (1/350 power/degree)
    }

    public double calcAngleFromPower(double power){
        return (power - 0.5) * 350.0;
    }

    @Override
    public void getTelemetry(Telemetry telemetry) {
        if((DEBUG & 4) != 0) {
            telemetry.addData("Mode", this.mode);
            // CAMERA AIM: telemetry.addData("CamAngle",currentCamAngleDeg);
            // CAMERA AIM: telemetry.addData("TargetAngle",targetCamAngleDeg);
            telemetry.addData("HiveBearingDeg", activeTarget ? lastDegreeToTurn : Double.NaN);
            telemetry.addData("FlowerHiveUp", flowerHiveUp);
            Position temp = aimResult;
            if(temp != null){
                // Floor distance to the aim point, same as AimMeasurement.distanceIn
                double distIn = Math.hypot(temp.unit.toInches(temp.x), temp.unit.toInches(temp.y));
                telemetry.addData("HiveDist", "%.1f in (%.2f m)", distIn, distIn * 0.0254);
                telemetry.addData("aim x", temp.x);
                telemetry.addData("aim y", temp.y);
                telemetry.addData("aim z", temp.z);
            }

        }
    }
}

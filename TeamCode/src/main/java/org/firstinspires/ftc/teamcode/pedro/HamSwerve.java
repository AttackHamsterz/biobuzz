package org.firstinspires.ftc.teamcode.pedro;

import android.os.Handler;
import android.os.Looper;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Pair;
import com.pedropathing.utils.Utils;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Swerve Drivetrain implementation.
 * Angles are in radians and positive rotation is to the left (CCW, top-down).
 *
 * @author Kabir Goyal
 * @author Baron Henderson
 *
 * Modified by 22548 for lots of sign errors.  This now uses the coordinate frame
 * listed on the website
 * <a href="https://pedropathing.com/docs/pathing/reference/coordinates">Coordinates</a>.
 */
public class HamSwerve implements Drivetrain {
    // Saved wheel angles are used only if every magnetic encoder is within this of its saved angle.
    // From replaying 84 back-to-back runs (Nov 6-29 logs): 5 would have started one pod 51 deg
    // wrong (stopped at 53, then straightened, looked 4.6 off). 4 had no wrong starts.
    private static final double SAVED_ANGLE_TOLERANCE_DEG = 4.0;
    // If every wheel looks at least this close to straight, the saved angles are ignored. Wheels
    // straightened by hand were within 10 in 68 of the 84 starts. Keep it under 12.9, which is what
    // a 90 deg strafe looks like to the encoders.
    private static final double STRAIGHT_TOLERANCE_DEG = 10.0;
    // Wait between cutting power and reading the angles to save
    private static final long ANGLE_SETTLE_MS = 100;

    private final List<SwervePod> pods;
    private final SwerveConfig config;

    private double lastForward = 0;
    private double lastStrafe = 0;
    private double lastRotation = 0;
    private double lastAvgScaling = 0;

    private double powerScaling;

    private final VoltageSensor voltageSensor;
    private final List<LynxModule> hubs;
    private volatile boolean assumeStraightStart = false;

    // Straightening the wheels at the end of auto. In the Nov-Dec 2026 logs, wheels on the floor
    // mostly stalled 5-25 deg short at steering power 0.30 and below, and always turned at 0.35 and up.
    private static final double STRAIGHTEN_MIN_TURN_POWER = 0.35; // raise if wheels stall short, lower if they wobble
    private static final double STRAIGHTEN_DONE_DEG = 4.0;        // close enough, stop using the minimum

    /**
     * @param pods SwervePods, coaxial or differential
     */
    public HamSwerve(HardwareMap hardwareMap, SwerveConfig config, SwervePod... pods) {
        this.config = config;
        this.voltageSensor = hardwareMap.voltageSensor.iterator().next();
        this.pods = Arrays.asList(pods);
        this.hubs = hardwareMap.getAll(LynxModule.class);

        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // The pods were built first with the same delay on the same thread, so their init() runs first
        new Handler(Looper.getMainLooper()).postDelayed(this::restoreAngles, 1000);
    }

    /** Auto: assume every wheel is straight or exactly backward, and don't use the saved angles.
     *  Call right after building, before the pods finish starting up (1 s). */
    public void assumeStraightStart() {
        assumeStraightStart = true;
    }

    /**
     * Works out which way the wheels point at INIT. The encoders repeat every 51.4 deg, so on
     * their own the pods can only assume they are within ~25 deg of straight.
     *
     * Auto: each wheel is straight or backward, whichever its encoder is closer to.
     *
     * Everything else: use the wheel angles saved when the last op mode stopped. It is all four
     * pods or none: if any encoder disagrees (a wheel was moved by hand), every pod keeps the
     * normal near-straight start. If all four already look straight the saved angles are ignored,
     * so straightening the wheels before INIT always clears a wrong saved angle.
     */
    private void restoreAngles() {
        for (SwervePod pod : pods)
            if (SwerveStorage.podIndex(pod.name()) < 0 || !(pod instanceof GearedCoaxialPod)) return;

        if (assumeStraightStart) {
            for (SwervePod p : pods) {
                GearedCoaxialPod pod = (GearedCoaxialPod) p;
                double measured = pod.getStartAngleFraction();
                double fraction = GearedCoaxialPod.straightOrBackward(measured);
                pod.setStartAngleFraction(fraction);
                RobotLog.ii("Hamsterz", "%s angle at auto INIT: measured %.1f deg, starting at %.1f",
                        pod.name(), measured * 360.0, fraction * 360.0);
            }
            return;
        }

        double[] saved = SwerveStorage.loadState();
        double[] fractions = new double[pods.size()];
        boolean straight = true;
        String mismatch = "";
        // Go through all four even after a mismatch, so the log shows every pod
        for (int i = 0; i < fractions.length; i++) {
            GearedCoaxialPod pod = (GearedCoaxialPod) pods.get(i);
            double measured = pod.getStartAngleFraction();
            if (saved == null) {
                RobotLog.ii("Hamsterz", "%s angle at INIT: measured %.1f deg, none saved", pod.name(), measured * 360.0);
                continue;
            }
            double savedRad = saved[SwerveStorage.podIndex(pod.name())];
            // "off" allows for the encoder repeating every 51.4 deg
            RobotLog.ii("Hamsterz", "%s angle at INIT: measured %.1f, saved %.1f deg, off %.1f",
                    pod.name(), measured * 360.0, Math.toDegrees(savedRad),
                    Math.IEEEremainder(measured * 360.0 - Math.toDegrees(savedRad), 360.0 / 7.0));
            if (Math.abs(measured) * 360.0 > STRAIGHT_TOLERANCE_DEG) straight = false;
            fractions[i] = GearedCoaxialPod.matchSavedAngle(measured, savedRad, SAVED_ANGLE_TOLERANCE_DEG);
            if (Double.isNaN(fractions[i])) mismatch += " " + pod.name();
        }
        if (saved == null) return;
        if (!mismatch.isEmpty()) {
            RobotLog.ii("Hamsterz", "Saved pod angles ignored, no match:%s", mismatch);
            return;
        }
        if (straight) {
            RobotLog.ii("Hamsterz", "Saved pod angles not needed: wheels are straight");
            return;
        }

        for (int i = 0; i < fractions.length; i++)
            ((GearedCoaxialPod) pods.get(i)).setStartAngleFraction(fractions[i]);
        RobotLog.ii("Hamsterz", "Saved pod angles used");
    }

    /** Stops the pods and saves the wheel angles for the next op mode. Call when an op mode stops. */
    public void saveAngles() {
        // Cut all power first, so the robot isn't still driving while we wait and write the file
        for (SwervePod pod : pods) {
            if (pod instanceof GearedCoaxialPod) {
                ((GearedCoaxialPod) pod).setDrivePower(0);
                ((GearedCoaxialPod) pod).setServoPower(0);
            }
        }

        // Let the wheels finish turning, then read them fresh
        try {
            Thread.sleep(ANGLE_SETTLE_MS);
        } catch (InterruptedException e) {
            // Hub reads fail on an interrupted thread, so there is no good angle to save
            Thread.currentThread().interrupt();
            return;
        }
        for (LynxModule hub : hubs)
            hub.clearBulkCache();

        double[] angles = new double[4];
        for (SwervePod pod : pods) {
            int index = SwerveStorage.podIndex(pod.name());
            if (index < 0 || !(pod instanceof GearedCoaxialPod)) return;
            GearedCoaxialPod geared = (GearedCoaxialPod) pod;
            if (!geared.isInitialized()) return; // stopped within 1 s of INIT, no real angle yet
            angles[index] = geared.getAngle();
        }
        SwerveStorage.saveState(angles[0], angles[1], angles[2], angles[3]);
    }

    /**
     * Stops following and holds pod angles while floating drive motors.
     */
    @Override
    public void stop() {
        stop(config.manualBrakeMode.get());
    }

    public void stop(boolean brake) {
        if (brake) {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } else {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        for (SwervePod pod : pods) {
            pod.move(pod.getAngle(), 0, true);
            pod.setToFloat();
        }
    }

    // For RunLog
    public List<SwervePod> getPods() { return pods; }
    public double getLastForward() { return lastForward; }
    public double getLastStrafe() { return lastStrafe; }
    public double getLastRotation() { return lastRotation; }
    public double getLastAvgScaling() { return lastAvgScaling; }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = new HashMap<>();

        map.put("forward", lastForward);
        map.put("strafe", lastStrafe);
        map.put("rotation", lastRotation);
        map.put("powerScaling", powerScaling);
        map.put("averageAngleScaling", lastAvgScaling);

        for (SwervePod pod : pods) {
            map.put(pod.name(), pod.debug());
        }

        return map;
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        if (Math.abs(xRadius - yRadius) < 0.001) return xRadius;

        //just using an ellipse here in case someone wanted to account for friction or something, but it should be a circle for most cases
        double cos = Math.cos(theta);
        double sin = Math.sin(theta);

        return 1.0 / Math.sqrt(
                (cos * cos) / (xRadius * xRadius) +
                        (sin * sin) / (yRadius * yRadius)
        );
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        // TeleOp uses manualBrakeMode; auto, the tests and the Foresight tuners use AUTO_BRAKE_MODE.
        if (manual ? config.manualBrakeMode.get() : Constants.AUTO_BRAKE_MODE)
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        else
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        applyDrive(powers, manual);
    }

    public void applyDrive(DrivePowers powers) {
        applyDrive(powers, true);
    }

    /**
     * @param manual true for driver (TeleOp) input. Pedro's Follower passes false for path
     *               following and hold, true for follower.manual() (checked in core 3.0.1).
     */
    public void applyDrive(DrivePowers powers, boolean manual) {
        if (powers == null) return;

        double forward = powers.forward();
        double strafe = -powers.strafe();
        double rotation = powers.turn();

        lastForward = forward;
        lastStrafe = strafe;
        lastRotation = rotation;

        boolean zeroTrans = Math.hypot(strafe, forward) < config.epsilon.get();
        boolean zeroRotation = Math.abs(rotation) < config.epsilon.get();

        Vector2D[] podVectors = computePodPowers(powers);

        // finding if any vector has magnitude > maxPowerScaling
        double maxMagnitude = 1;
        for (int i = 0; i < podVectors.length; i++) {
            if (config.voltageCompensation.get()) {
                double voltageNormalized = getVoltageNormalized();
                podVectors[i] = podVectors[i].times(voltageNormalized);
            }
            maxMagnitude = Math.max(maxMagnitude, podVectors[i].magnitude());
        }

        powerScaling = 1 / maxMagnitude;

        // Find the avg scaling constant (avg of cos(angle error))
        double avgScaling = 0;

        for (int i = 0; i < pods.size(); i++) {
            double currentRad = pods.get(i).getAngle();

            // ask the pod to translate the wheel-space theta into the encoder frame
            double targetRad = pods.get(i).adjustThetaForEncoder(podVectors[i].theta());

            // compute shortest signed error in radians using MathFunctions
            double mag = Angle.smallestDifference(currentRad, targetRad);
            double dir = Angle.turnDirection(currentRad, targetRad);
            double errorRad = (mag == Math.PI) ? -Math.PI : mag * dir;

            avgScaling += Math.abs(Math.cos(errorRad));
        }

        avgScaling /= pods.size();

        // Auto only: don't push until the pods have turned. Plain cos scaling still pushes ~70%
        // with the pods 45 deg off, so near the target (low forward power, big steering swings) the
        // robot shoves the wrong way while turning, overshoots, and the correction flips. Ramp
        // power from 0 at AUTO_ALIGN_GATE_DEG of average pod error up to full at 0 deg. Pods can
        // still reach any angle, so nothing stops the robot from reaching the target.
        if (!manual) {
            double gateCos = Math.cos(Math.toRadians(Constants.AUTO_ALIGN_GATE_DEG));
            avgScaling = Range.clip((avgScaling - gateCos) / (1 - gateCos), 0, 1);
        }
        lastAvgScaling = avgScaling;

        for (int podNum = 0; podNum < pods.size(); podNum++) {
            // Normalizing if necessary while preserving relative sizes
            Vector2D finalVector = podVectors[podNum].times(1 / maxMagnitude);

            // Small commands can't overcome static friction, so a nearly-finished path correction
            // stalls short of the target. Lift any real command above the friction threshold.
            double power = finalVector.magnitude();
            if (power > config.epsilon.get())
                power = Constants.STATIC_DRIVE_POWER + (1 - Constants.STATIC_DRIVE_POWER) * power;

            pods.get(podNum).move(finalVector.theta(), power * avgScaling,
                    zeroTrans && zeroRotation && config.zeroPowerBehavior.get() == SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);
        }
    }

    public Vector2D[] computePodPowers(DrivePowers powers) {
        double forward = powers.forward();
        double strafe = -powers.strafe();
        double rotation = powers.turn();

        Vector2D[] podVectors = new Vector2D[pods.size()];
        Vector2D rawTrans = Vector2D.polar(Range.clip(Math.hypot(strafe, forward), 0, 1), Math.atan2(forward, strafe));

        boolean zeroTrans = rawTrans.magnitude() < config.epsilon.get();
        boolean zeroRotation = Math.abs(rotation) < config.epsilon.get();

        double rotationScalar = (zeroRotation) ? 0 : rotation;

        for (int i = 0; i < pods.size(); i++) {
            SwervePod pod = pods.get(i);

            Vector2D translationVector = zeroTrans ? Vector2D.zero() : rawTrans;
            Vector2D rotationVector = Vector2D.polar(rotationScalar, Math.atan2(pod.getOffset().y(), pod.getOffset().x()))
                    .rotate(Math.PI / 2);

            podVectors[i] = translationVector.plus(rotationVector);
            if (config.zeroPowerBehavior.get() == SwerveConfig.ZeroPowerBehavior.X_LOCK
                    && zeroTrans && zeroRotation) {
                rotationVector = rotationVector.rotate(-Math.PI / 2);
                podVectors[i] = rotationVector;
            }
        }

        return podVectors;
    }

    /** End of auto: turns the wheels straight, with enough steering power that they don't stall short */
    public void straighten(){
        zero(STRAIGHTEN_MIN_TURN_POWER);
    }

    public void zero(){
        zero(0);
    }

    private void zero(double minTurnPower){
        double forward = 1;
        double strafe = 0;
        double rotation = 0;

        lastForward = forward;
        lastStrafe = strafe;
        lastRotation = rotation;

        Vector2D[] podVectors = computePodPowers(new DrivePowers(forward, strafe, rotation));

        // finding if any vector has magnitude > maxPowerScaling
        double maxMagnitude = 1;
        for (int i = 0; i < podVectors.length; i++) {
            if (config.voltageCompensation.get()) {
                double voltageNormalized = getVoltageNormalized();
                podVectors[i] = podVectors[i].times(voltageNormalized);
            }
            maxMagnitude = Math.max(maxMagnitude, podVectors[i].magnitude());
        }

        powerScaling = 1 / maxMagnitude;

        // Find the avg scaling constant (avg of cos(angle error))
        double avgScaling = 0;

        for (int i = 0; i < pods.size(); i++) {
            double currentRad = pods.get(i).getAngle();

            // ask the pod to translate the wheel-space theta into the encoder frame
            double targetRad = pods.get(i).adjustThetaForEncoder(podVectors[i].theta());

            // compute shortest signed error in radians using MathFunctions
            double mag = Angle.smallestDifference(currentRad, targetRad);
            double dir = Angle.turnDirection(currentRad, targetRad);
            double errorRad = (mag == Math.PI) ? -Math.PI : mag * dir;

            avgScaling += Math.abs(Math.cos(errorRad));
        }

        avgScaling /= pods.size();
        lastAvgScaling = avgScaling;

        for (int podNum = 0; podNum < pods.size(); podNum++) {
            GearedCoaxialPod pod = (GearedCoaxialPod)pods.get(podNum);
            pod.move(podVectors[podNum].theta(), 0, false, false, minTurnPower, STRAIGHTEN_DONE_DEG);
        }
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        double lambda = 1.0;

        Vector2D[] currentPowers = computePodPowers(current);
        Vector2D[] deltaPowers = computePodPowers(delta);

        for (int i = 0; i < currentPowers.length; i++) {
            Vector2D a = currentPowers[i];
            Vector2D b = deltaPowers[i];

            double quadraticTerm = b.magnitudeSquared();
            double linearTerm = 2 * a.dot(b);
            double constantTerm = a.magnitudeSquared() - 1;

            Pair<Double, Double> wheelSolution = Utils.solveQuadratic(quadraticTerm, linearTerm, constantTerm);

            double t1 =  wheelSolution.first();
            double t2 = wheelSolution.second();

            if (t1 >= 0.0 && t1 < lambda) lambda = t1;
            if (t2 >= 0.0 && t2 < lambda) lambda = t2;
        }

        return Utils.clamp(lambda, 0.0, 1.0);
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        for (SwervePod pod : pods) {
            if (behavior == DcMotor.ZeroPowerBehavior.BRAKE)
                pod.setToBreak();
            else
                pod.setToFloat();
        }
    }

    /** Battery voltage now (one hub read). RunLog writes it into each log's settings header. */
    public double getBatteryVoltage() {
        return voltageSensor.getVoltage();
    }

    /**
     * @return normalized voltage for voltage compensation
     */
    private double getVoltageNormalized() {
        double voltage = voltageSensor.getVoltage();
        double nominalVoltage = config.nominalVoltage.get();
        double staticFrictionCoefficient = config.staticFrictionCoefficient.get();
        return (nominalVoltage - (nominalVoltage * staticFrictionCoefficient)) / (voltage
                - ((nominalVoltage * nominalVoltage / voltage) * staticFrictionCoefficient));
    }
}


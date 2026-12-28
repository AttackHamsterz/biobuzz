package org.firstinspires.ftc.teamcode.pedro; // Use your actual package name

import android.os.Handler;
import android.os.Looper;

import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Utils;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashMap;
import java.util.Map;

/**
 * Implements a coaxial swerve pod with a geared servo for increased torque
 * The pods drive bevel gears should all be on the left side of the robot
 * CCW (forward) drive motor should roll the robot forward
 * CCW (forward) servo motor should turn the wheel left
 */
public class GearedCoaxialPod implements SwervePod {
    private static final double TWO_PI = Math.PI * 2.0;
    private static final double ENCODER_TICS_PER_REV = 4000.0;
    private static final double ENCODER_GEAR_RATIO = 7.0;
    private static final double ELC_SCALE_FACTOR = 1.0 / (ENCODER_TICS_PER_REV * ENCODER_GEAR_RATIO);

    private final String name;
    private final DcMotorEx motor;
    private final CRServo servo;
    private final AnalogInput encoder;

    private final Controller turnController;
    private final Vector2D podOffset;

    private final double analogMinVoltage;
    private final double analogMaxVoltage;
    private final double analogZeroVoltage;
    private volatile double startAngleFraction;
    private volatile boolean initialized = false; // getAngle() is wrong until init() has run

    private final double servoCachingThreshold;
    private final double motorCachingThreshold;
    private double lastDrivePower = 0;
    private double lastTurnPower = 0;
    private final boolean flipDigitalEncoder;
    private boolean applyDrivePower = true;

    // Replicate the constructor you use in Constants.java
    public GearedCoaxialPod(HardwareMap hardwareMap, CoaxialPodConfig config)
    {
        name = config.name.get();
        motor = hardwareMap.get(DcMotorEx.class, name + "Motor");
        servo = hardwareMap.get(CRServo.class, name + "Servo");
        encoder = hardwareMap.get(AnalogInput.class, name + "Encoder");
        turnController = config.turnController.get();
        podOffset = config.podOffset.get();
        analogMinVoltage = config.analogMinVoltage.get();
        analogMaxVoltage = config.analogMaxVoltage.get();
        // Saved on the hub by Swerve Calibration, otherwise the Constants.java zero
        analogZeroVoltage = SwerveStorage.loadZero(name, config.angleOffsetRad.get());
        servoCachingThreshold = config.servoCachingThreshold.get();
        motorCachingThreshold = config.motorCachingThreshold.get();
        // Counter acts the control hub flipping the encoder when reversing the motor
        flipDigitalEncoder = config.driveDirection.get() == DcMotorSimple.Direction.REVERSE;
        motor.setDirection(config.driveDirection.get());
        servo.setDirection(config.servoDirection.get());
        setToFloat();
        servo.setPower(0);

        // Final step: init zero angle after hardware is stable (1000ms)
        new Handler(Looper.getMainLooper()).postDelayed(this::init, 1000);
    }

    public void disableDrivePower(){
        applyDrivePower = false;
    }
    public void enableDrivePower(){
        applyDrivePower = true;
    }

    /**
     * Initialize the pod by comparing the current analog voltage to the expected voltage
     */
    public void init(){
        // Current pod voltage
        double currentVoltage = encoder.getVoltage();

        // Determine how far away from our zero angle orientation voltage
        double errorVoltage = currentVoltage - analogZeroVoltage;
        errorVoltage = errorVoltage % 3.3;
        if (errorVoltage > 1.65)
            errorVoltage -= 3.3;
        else if (errorVoltage < -1.65)
            errorVoltage += 3.3;

        // Convert voltage error to start angle fraction
        startAngleFraction = errorVoltage / (analogMaxVoltage - analogMinVoltage) / ENCODER_GEAR_RATIO;

        // Reset the encoder now that we know the angle offset from zero
        motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        initialized = true;
    }

    public boolean isInitialized(){
        return initialized;
    }

    /**
     * The magnetic encoder repeats 7 times per wheel turn, so init() can only assume the wheel is
     * near straight. This uses a saved angle to pick the right one of the 7.
     * @param measuredFraction start angle from init(), in wheel turns
     * @param savedRad saved wheel angle in radians
     * @return the start angle in wheel turns, or NaN if the encoder doesn't agree with savedRad
     */
    static double matchSavedAngle(double measuredFraction, double savedRad, double toleranceDeg){
        double savedFraction = savedRad / TWO_PI;
        double repeats = Math.rint((savedFraction - measuredFraction) * ENCODER_GEAR_RATIO);
        double fraction = measuredFraction + repeats / ENCODER_GEAR_RATIO;
        if (!(Math.abs(fraction - savedFraction) * 360.0 <= toleranceDeg))
            return Double.NaN;
        return fraction - Math.rint(fraction); // -0.5 to 0.5 turns
    }

    /**
     * For auto, where the wheels are set straight but may face backward. A straight wheel reads
     * near 0 deg and a backward one near +/-25.7, so this picks whichever is closer.
     * @param measuredFraction start angle from init(), in wheel turns
     * @return the start angle in wheel turns, near 0 or near half a turn
     */
    static double straightOrBackward(double measuredFraction){
        // Halfway between the two readings: 12.9 deg
        if (Math.abs(measuredFraction) <= 0.25 / ENCODER_GEAR_RATIO)
            return measuredFraction;
        return matchSavedAngle(measuredFraction, Math.PI, 360.0);
    }

    public void setStartAngleFraction(double fraction){
        startAngleFraction = fraction;
    }

    @Override
    public String name() {
        return name;
    }

    @Override
    public Vector2D getOffset() {
        return podOffset;
    }

    @Override
    public double getAngle() {
        // Encoder position after zeroing gives us our angle
        int encoderCount = flipDigitalEncoder ? -motor.getCurrentPosition() : motor.getCurrentPosition();
        return ((((double)encoderCount * ELC_SCALE_FACTOR + startAngleFraction) + 1.0) % 1.0) * TWO_PI;
    }

    @Override
    public double adjustThetaForEncoder(double wheelTheta) {
        // Pedro Pathing is 0 degrees to the right, 90 forward, 180 left and 270 down
        // Our encoder is 270 degrees to the right, 0 forward, 90 left, 180 down
        return Angle.normalize((wheelTheta - Math.PI / 2.0));
    }

    public double targetAngle = 0;
    public double targetPower = 0;

    // Last move() values for RunLog (encoder frame, after the >90 deg flip). Captured here so
    // logging adds no extra hardware reads.
    public double logActualDeg = 0;
    public double logDesiredDeg = 0;
    public double logErrorDeg = 0;
    public double logTurnPower = 0;
    public double logDrivePower = 0;

    @Override
    public void move(double targetAngleRad, double drivePower, boolean ignoreAngleChanges) {
        move(targetAngleRad, drivePower, ignoreAngleChanges, true);
    }

    public void move(double targetAngleRad, double drivePower, boolean ignoreAngleChanges, boolean minimizeRotation) {
        move(targetAngleRad, drivePower, ignoreAngleChanges, minimizeRotation, 0, 0);
    }

    /**
     * @param minTurnPower least steering power to use while the wheel is more than minTurnErrorDeg
     *                     from its target, so it doesn't stall short (0 = off)
     */
    public void move(double targetAngleRad, double drivePower, boolean ignoreAngleChanges, boolean minimizeRotation,
                     double minTurnPower, double minTurnErrorDeg) {
        drivePower *= Constants.TESTING_POWER_LIMIT;
        // Debug
        targetAngle = targetAngleRad * 180.0 / Math.PI;
        targetPower = drivePower;

        // Convert hardware angle to radians and normalize
        double actualRad = getAngle();
        actualRad = Angle.normalize(actualRad);
        double desiredRad = adjustThetaForEncoder(targetAngleRad);

        // Shortest-path error in radians (signed)
        double mag = Angle.smallestDifference(actualRad, desiredRad);
        double dir = Angle.turnDirection(actualRad, desiredRad);
        double signedRad = mag * dir;//(mag == Math.PI) ? -Math.PI : mag * dir;

        // PID uses radians (tune PIDF for radian error)
        double errorRad = signedRad;

        // Minimize rotation: flip + invert drive if > 90°
        if (minimizeRotation && Math.abs(errorRad) > (Math.PI / 2.0)) {
            // add 180 degrees (pi radians)
            desiredRad = Angle.normalize(desiredRad + Math.PI);
            drivePower = -drivePower;

            // recompute signed error
            mag = Angle.smallestDifference(actualRad, desiredRad);
            dir = Angle.turnDirection(actualRad, desiredRad);
            signedRad = mag * dir;//(mag == Math.PI) ? -Math.PI : mag * dir;
            errorRad = signedRad;
        }

        // Setpoint close to current so PID follows shortest path
        double turnPower;
        if (Math.abs(errorRad) < (2.0 * Math.PI / 180.0)) {
            turnPower = Utils.clamp(
                    turnController.calculate(0, errorRad),
                    -1.0,
                    1.0);
        } else {
            turnPower = Utils.clamp(
                    turnController.calculate(Angle.turnDirection(actualRad, desiredRad), errorRad),
                    -1.0, 1.0
            );
        }

        // Only raises power that already pushes toward the target, never the controller's braking
        if (Math.abs(errorRad) > Math.toRadians(minTurnErrorDeg) && turnPower * errorRad > 0
                && Math.abs(turnPower) < minTurnPower)
            turnPower = Math.copySign(minTurnPower, errorRad);

        logActualDeg = Math.toDegrees(actualRad);
        logDesiredDeg = Math.toDegrees(desiredRad);
        logErrorDeg = Math.toDegrees(errorRad);
        logTurnPower = ignoreAngleChanges ? 0 : turnPower;
        logDrivePower = drivePower;

        // Avoid overshoot
        if (ignoreAngleChanges) {
            lastTurnPower = 0;
            servo.setPower(0);
        } else if (Math.abs(turnPower - lastTurnPower) > servoCachingThreshold || (turnPower == 0 && lastTurnPower != 0)) {
            lastTurnPower = turnPower;
            servo.setPower(turnPower);
        }

        if (Math.abs(drivePower - lastDrivePower) > motorCachingThreshold || (drivePower == 0 && lastDrivePower != 0)) {
            lastDrivePower = drivePower;
            if (applyDrivePower)
                motor.setPower(drivePower);
        }
    }

    @Override
    public void setToFloat() {
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void setToBreak() {
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = new HashMap<>();
        map.put("servoName", name);
        map.put("angleAfterOffsetDeg", Math.toDegrees(getAngle()));
        map.put("servoPower", servo.getPower());
        map.put("drivePower", motor.getPower());
        return map;
    }

    // Tuning helpers
    public double getVoltage(){
        return encoder.getVoltage();
    }

    public int getEncoderCount(){
        return flipDigitalEncoder ? -motor.getCurrentPosition() : motor.getCurrentPosition();
    }

    public double getStartAngleFraction(){
        return startAngleFraction;
    }

    public void setDrivePower(double power){
        lastDrivePower = power;
        if(applyDrivePower)
            motor.setPower(power);
    }

    public void setServoPower(double power){
        lastTurnPower = power;
        servo.setPower(power);
    }
}
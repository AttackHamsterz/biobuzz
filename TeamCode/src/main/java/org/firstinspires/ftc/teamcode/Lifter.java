package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Lifter extends RobotPart{

    private static final double UP_KP = 0.01;
    private static final double UP_KI = 0.0;
    private static final double UP_KD = 0.0;
    private static final double UP_KF = 0.05;

    private static final double DOWN_KP = 0.003;
    private static final double DOWN_KI = 0.0;
    private static final double DOWN_KD = 0.0;
    private static final double DOWN_KF = 0.001;

    private static final double MAX_INTEGRAL = 0.1;
    private static final double INTEGRAL_ZONE = 50.0;

    private static final int DOWN_TICKS = 0;
    private static final int UP_TICKS = 260;

    private final DcMotorEx liftMotor;

    private final ElapsedTime timer = new ElapsedTime();
    private int targetPosition = 0;
    private double lastError = 0.0;
    private double integralSum = 0.0;
    private double lastTime = 0.0;

    public Lifter(StandardSetupOpMode ssom){
        this.ssom = ssom;
        liftMotor = ssom.hardwareMap.get(DcMotorEx.class, "liftMotor");

        liftMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        liftMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        liftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void lift(){
        targetPosition = UP_TICKS;
    }

    public void drop(){
        targetPosition = DOWN_TICKS;
    }

    @Override
    public void init() {
        targetPosition = 0;
    }

    @Override
    public void start(){
        timer.reset();
        lastTime = timer.seconds();
    }

    @Override
    public void loop() {
        if(!ssom.ignoreGamepad){
            // Time
            double currentTime = timer.seconds();
            double dt = currentTime = lastTime;
            lastTime = currentTime;

            // Position and error
            int currentPosition = liftMotor.getCurrentPosition();
            double error = targetPosition - currentPosition;

            // Proportional
            double pTerm = error * ((targetPosition == DOWN_TICKS) ? DOWN_KP : UP_KP);

            // Integral
            double iTerm = 0.0;
            if (Math.abs(error) < INTEGRAL_ZONE) {
                iTerm *= Range.clip(((targetPosition == DOWN_TICKS) ? DOWN_KI : UP_KI) * error * dt, -MAX_INTEGRAL, MAX_INTEGRAL);
            }

            // Derivative (change in error over time)
            double derivative = (error - lastError) / dt;
            double dTerm = ((targetPosition == DOWN_TICKS) ? DOWN_KD : UP_KD) * derivative;
            lastError = error;

            // Feedforward
            double fTerm = ((targetPosition == DOWN_TICKS) ? DOWN_KF : UP_KF);

            // Combine and clamp to valid motor power range
            double output = Range.clip(pTerm + iTerm + dTerm + fTerm, -0.15, 1.0);
            liftMotor.setPower(output);
        }
    }

    @Override
    public void getTelemetry(Telemetry telemetry) {
        if((DEBUG & 32) != 0) {
            telemetry.addData("currentLiftPosition", liftMotor.getCurrentPosition());
            telemetry.addData("isBusy", liftMotor.isBusy());
        }
    }
}
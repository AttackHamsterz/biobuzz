package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

public class Lifter extends RobotPart{
    private static final double UP_KP = 0.005;
    private static final double UP_KI = 0.0;
    private static final double UP_KD = 0.0;
    private static final double UP_KF = 0.05;

    private static final double DOWN_KP = 0.003;
    private static final double DOWN_KI = 0.0;
    private static final double DOWN_KD = 0.0;
    private static final double DOWN_KF = 0.01;

    private static final int DOWN_TICKS = 2;
    private static final int POLLEN_TICKS = 160;
    private static final int NECTAR_TICKS = 160;
    private static final double DOWN_POWER = 0.3;
    private static final double UP_POWER = 1.0;

    private final DcMotorEx liftMotor;

    public Lifter(StandardSetupOpMode ssom){
        this.ssom = ssom;
        liftMotor = ssom.hardwareMap.get(DcMotorEx.class, "liftMotor");

        liftMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        liftMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        liftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        liftMotor.setPower(0);
    }

    public void lift(){
        liftMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        liftMotor.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        liftMotor.setTargetPosition(NECTAR_TICKS);
        liftMotor.setPower(UP_POWER);
    }

    public void drop(){
        liftMotor.setTargetPosition(DOWN_TICKS);
        liftMotor.setPower(DOWN_POWER);

        // Schedule a thread to kill all power
        ScheduledExecutorService scheduler = Executors.newSingleThreadScheduledExecutor();
        scheduler.schedule(() -> {
            liftMotor.setPower(0);
            scheduler.shutdown(); // Shut down the thread so the JVM can exit
        }, 800, TimeUnit.MILLISECONDS);
    }

    @Override
    public void init() {

    }

    @Override
    public void start(){

    }

    @Override
    public void loop() {
        if( ssom.launcher.isFlowerMode()){
            if(ssom.gamepad1.left_bumper)
                liftMotor.setTargetPosition(POLLEN_TICKS);
            if(ssom.gamepad1.right_bumper)
                liftMotor.setTargetPosition(NECTAR_TICKS);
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
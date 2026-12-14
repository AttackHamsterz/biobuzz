package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Intake extends RobotPart{
    // Belt power while launching, in teleop and auto. Slower than the intake so the flywheel
    // recovers between balls. 11-29 pollen logs: 0.9 = balls 0.2 s apart, RPM stacked down ~550;
    // 0.5 = 0.55-0.7 s apart, only 3 balls in a 2 s window. The flywheel recovers in ~0.35 s,
    // so 0.7 aims for ~0.4 s spacing. Nectar 0.7 is a starting guess, not yet measured.
    public static final double POLLEN_LAUNCH_POWER = 0.65;
    public static final double NECTAR_LAUNCH_POWER = 0.7;
    private static final double ENOUGH_JOYSTICK = 0.1;
    private final DcMotor pollenMotor;
    private final DcMotor nectarMotor;
    private final VoltageSensor voltageSensor;

    public Intake(StandardSetupOpMode ssom){
        this.ssom = ssom;
        pollenMotor = ssom.hardwareMap.get(DcMotor.class,"pollenIntake"); //need to define channel
        pollenMotor.setDirection(DcMotor.Direction.REVERSE);
        nectarMotor = ssom.hardwareMap.get(DcMotor.class,"nectarIntake"); //need to define channel
        nectarMotor.setDirection(DcMotor.Direction.REVERSE);
        voltageSensor = ssom.hardwareMap.voltageSensor.iterator().next();
    }

    @Override
    public void init() {

    }

    @Override
    public void start() {

    }

    public void setPower(double power){
        nectarMotor.setPower(Range.clip(power, -1.0, 1.0));
        pollenMotor.setPower(Range.clip(power, -1.0, 1.0));
    }

    public void setNectarPower(double power){
        nectarMotor.setPower(Range.clip(power, -1.0, 1.0));
    }

    public void setPollenPower(double power){
        pollenMotor.setPower(Range.clip(power,-1.0,1.0));
    }

    // ---- Logging getters (LaunchLog) ----
    // getPower returns the SDK's cached last-set power, no hub read
    public double getPollenPower() { return pollenMotor.getPower(); }
    public double getNectarPower() { return nectarMotor.getPower(); }
    // Current is a separate hub read each (~2-3 ms); LaunchLog only calls these if LOG_CURRENT
    public double getPollenAmps() { return ((DcMotorEx) pollenMotor).getCurrent(CurrentUnit.AMPS); }
    public double getNectarAmps() { return ((DcMotorEx) nectarMotor).getCurrent(CurrentUnit.AMPS); }

    @Override
    public void loop() {
        if(!ssom.ignoreGamepad){
            // The drive intakes with the left and right trigger while
            // driving.  To fire they hold down the left and right bumpers.
            // Latched in BallStopper so the feed doesn't stop/start when the flywheel reading
            // flickers across the ready threshold
            boolean ready = ssom.ballStopper != null && ssom.ballStopper.isLaunching();
            if (ssom.gamepad2.left_trigger > ENOUGH_JOYSTICK)
                pollenMotor.setPower(-ssom.gamepad2.left_trigger);
            else if(ssom.gamepad1.left_bumper && ready) {
                double power = POLLEN_LAUNCH_POWER;
                if (voltageSensor != null) {
                    double voltage = voltageSensor.getVoltage();
                }
                pollenMotor.setPower(power);
            }
            else if (ssom.gamepad1.left_trigger > ENOUGH_JOYSTICK)
                pollenMotor.setPower(ssom.gamepad1.left_trigger);
            else
                pollenMotor.setPower(0);

            if (ssom.gamepad2.right_trigger > ENOUGH_JOYSTICK)
                nectarMotor.setPower(-ssom.gamepad2.right_trigger);
            else if(ssom.gamepad1.right_bumper && ready) {
                nectarMotor.setPower(NECTAR_LAUNCH_POWER);
            }
            else if(ssom.gamepad1.right_trigger > ENOUGH_JOYSTICK)
                nectarMotor.setPower(ssom.gamepad1.right_trigger);
            else
                nectarMotor.setPower(0);
        }
    }

    @Override
    public void getTelemetry(Telemetry telemetry) {
        if((DEBUG & 8) != 0){
            telemetry.addData("Nectar Motor Power", nectarMotor.getPower());
            telemetry.addData("Pollen motor power", pollenMotor.getPower());
        }
    }
}

package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.GearedCoaxialPod;
import org.firstinspires.ftc.teamcode.pedro.HamSwerve;
import org.firstinspires.ftc.teamcode.pedro.SwerveStorage;

import java.util.List;

@TeleOp(name="TeleOp: Swerve Calibration", group="B")
public class SwerveCalibrationOpMode extends OpMode {

    private List<LynxModule> allHubs;
    private Pod flPod;
    private Pod frPod;
    private Pod blPod;
    private Pod brPod;
    private Follower follower;
    private String saveStatus = "";
    private HamSwerve swerve;

    /**
     * A pod has everything we need for swerve.  This module uses the analog
     * port to zero the wheel on a voltage (angle).  The wheel must be within
     * +/- 50 degrees to center correctly.  Once zeroed we switch to the digital
     * encoder tics from the motor input for the current angle of the wheel.
     */
    private class Pod{
        public final GearedCoaxialPod pod;
        public double zeroVoltage;
        private double minVoltage;
        private double maxVoltage;
        public int encoderCount;
        public double angle = 0;
        public boolean minmax = false;
        public boolean verbose = false;

        public Pod(GearedCoaxialPod pod, double zeroVoltage){
            // Hardware mapping
            this.pod = pod;
            this.zeroVoltage = zeroVoltage;
            this.minVoltage = zeroVoltage;
            this.maxVoltage = zeroVoltage;
        }

        public void update() {
            angle = pod.getAngle() * 180.0 / Math.PI;
            encoderCount = pod.getEncoderCount();

            // Watch for min and max voltages
            double voltage = pod.getVoltage();
            if(voltage < minVoltage)
                minVoltage = voltage;
            if(voltage > maxVoltage)
                maxVoltage = voltage;
        }

        public void zero(){
            zeroVoltage = pod.getVoltage();
        }

        public void getTelemetry(Telemetry telemetry, String prefix){
            telemetry.addData(prefix + " zeroVoltage", zeroVoltage);
            telemetry.addData(prefix + " currVoltage", pod.getVoltage());
            if(minmax) {
                telemetry.addData(prefix + " min", minVoltage);
                telemetry.addData(prefix + " max", maxVoltage);
            }
            if(verbose) {
                telemetry.addData(prefix + " startAngle", pod.getStartAngleFraction() * 360.0);
                telemetry.addData(prefix + " angle", angle);
                telemetry.addData(prefix + " count", encoderCount);
                telemetry.addData(prefix + " tpower", pod.targetPower);
                telemetry.addData(prefix + " tangle", pod.targetAngle);
            }
        }
    }

    @Override
    public void init(){
        // 1. Get all hubs (Control Hub + Expansion Hub)
        allHubs = hardwareMap.getAll(LynxModule.class);

        // 2. Set to AUTO mode for multi-threading
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Setup swerve pods
        GearedCoaxialPod flGPod = new GearedCoaxialPod(hardwareMap, Constants.frontLeft);
        GearedCoaxialPod frGPod = new GearedCoaxialPod(hardwareMap, Constants.frontRight);
        GearedCoaxialPod blGPod = new GearedCoaxialPod(hardwareMap, Constants.backLeft);
        GearedCoaxialPod brGPod = new GearedCoaxialPod(hardwareMap, Constants.backRight);
        flGPod.disableDrivePower();
        frGPod.disableDrivePower();
        blGPod.disableDrivePower();
        brGPod.disableDrivePower();

        double[] zeroes = SwerveStorage.loadZeroes();
        saveStatus = "Zeros in use: " + SwerveStorage.zeroSource();
        flPod = new Pod(flGPod, zeroes[0]);
        frPod = new Pod(frGPod, zeroes[1]);
        blPod = new Pod(blGPod, zeroes[2]);
        brPod = new Pod(brGPod, zeroes[3]);

        swerve = new HamSwerve(hardwareMap, Constants.driveConfig,
                blGPod, flGPod, brGPod, frGPod);
        Foresight foresight = new Foresight(Constants.foresightConfig);
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        follower = new Follower(localizer, swerve, foresight);
    }

    @Override
    public void start(){
        // Init the pods right before we start looping
        // Magnetic encoder should have settled
        // Read it fresh, in case the wheels were moved since INIT
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        flPod.pod.init();
        frPod.pod.init();
        blPod.pod.init();
        brPod.pod.init();
    }

    @Override
    public void loop() {
        // Clear cache at the start of each loop cycle
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        if(gamepad1.aWasPressed()){
            flPod.zero();
            frPod.zero();
            brPod.zero();
            blPod.zero();
            saveZeros();
        }
        else if (gamepad1.bWasPressed()){
            flPod.minmax = !flPod.minmax;
            frPod.minmax = !frPod.minmax;
            brPod.minmax = !brPod.minmax;
            blPod.minmax = !blPod.minmax;
        }
        else if (gamepad1.yWasPressed()){
            flPod.verbose = !flPod.verbose;
            frPod.verbose = !frPod.verbose;
            brPod.verbose = !brPod.verbose;
            blPod.verbose = !blPod.verbose;
        }
        else if (gamepad1.rightBumperWasPressed()){
            SwerveStorage.clearState();
        }

        double f = -gamepad1.left_stick_y * Constants.TESTING_POWER_LIMIT;    // Up on stick is negative but we want the robot to go forward (positive y)
        double l = -gamepad1.left_stick_x * Constants.TESTING_POWER_LIMIT;    // Left on stick is negative, want positive to match autonomous follower
        double t = -gamepad1.right_stick_x * Constants.TESTING_POWER_LIMIT;   // Left on stick is negative but we want a positive CCW rotation)

        if(gamepad1.dpad_up){
            flPod.pod.setDrivePower(f);
            flPod.pod.setServoPower(-l);
        }
        else if(gamepad1.dpad_right){
            frPod.pod.setDrivePower(f);
            frPod.pod.setServoPower(-l);
        }
        else if(gamepad1.dpad_left) {
            blPod.pod.setDrivePower(f);
            blPod.pod.setServoPower(-l);
        }
        else if(gamepad1.dpad_down) {
            brPod.pod.setDrivePower(f);
            brPod.pod.setServoPower(-l);
        }
        else if(gamepad1.x)
        {
            swerve.zero();
        }
        else{
            follower.manual(f, l, t);
            follower.update();
        }

        flPod.update();
        frPod.update();
        blPod.update();
        brPod.update();

        getTelemetry(telemetry);
    }

    private void saveZeros() {
        // An unplugged encoder reads about 0 V
        for (Pod p : new Pod[]{flPod, frPod, blPod, brPod}) {
            if(p.zeroVoltage < 0.005) {
                saveStatus = "NOT SAVED: " + p.pod.name() + " reads 0 V. Check encoder cables";
                return;
            }
        }
        boolean saved = SwerveStorage.saveZeroes(flPod.zeroVoltage, frPod.zeroVoltage,
                blPod.zeroVoltage, brPod.zeroVoltage);
        saveStatus = saved ? "Zeros SAVED. Stop and INIT to check them" : "SAVE FAILED";
    }

    public void getTelemetry(Telemetry telemetry) {
        telemetry.addLine(saveStatus);
        telemetry.addLine("Align wheels with tool so gears are all facing right (while facing robot front)");
        telemetry.addLine("x saves zeroVoltage, circle min/max, triangle verbose");
        telemetry.addLine("Right bumper deletes position file from robot");
        flPod.getTelemetry(telemetry, "frontLeft");
        frPod.getTelemetry(telemetry, "frontRight");
        blPod.getTelemetry(telemetry, "backLeft");
        brPod.getTelemetry(telemetry, "backRight");
        telemetry.update();
    }
}

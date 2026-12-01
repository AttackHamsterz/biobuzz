package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import com.qualcomm.robotcore.hardware.Servo;

import java.util.Timer;

public class BallStopper extends RobotPart {

    //public Servo ballServo = null;
    public Servo pollenServo;
    public Servo nectarServo;

    // Latched launch permission, shared with Intake (read from its thread)
    private volatile boolean launching = false;

    private static final double POLLEN_OPEN = 0.5;
    private static final double NECTAR_OPEN = 0.5;
    private static final double POLLEN_CLOSED = 0.75;
    private static final double NECTAR_CLOSED = 0.25;

    //private static final double NECTAR_POLLEN_OPEN = 0.0;
    //private static final double NECTAR_OPEN = 0.25;
    //private static final double ALL_CLOSED = 0.5;
    //private static final double POLLEN_OPEN = 0.8;
    //private static final double POLLEN_NECTAR_OPEN = 1.00;

    private static final int CLEAR_MS = 500;
    // Driver override: a hive shot that is waiting on auto-aim fires anyway once the flywheel has
    // been ready this long with the bumper still held (aim stuck, or driver steering by hand).
    private static final int AIM_GRACE_MS = 1000;
    private long readySinceMs = -1;              // when the flywheel first read ready this hold, -1 = not yet
    private volatile boolean graceFired = false; // this hold's shot was released by the override (LaunchLog)

    public BallStopper(StandardSetupOpMode ssom) {
        this.ssom = ssom;
        //ballServo = ssom.hardwareMap.get(Servo.class, "ballStop");
        //ballServo.setPosition(ALL_CLOSED);
        pollenServo = ssom.hardwareMap.get(Servo.class, "pollenServo");
        nectarServo = ssom.hardwareMap.get(Servo.class, "nectarServo");
    }

    @Override
    public void init() {
        pollenServo.setPosition(POLLEN_CLOSED);
        nectarServo.setPosition(NECTAR_CLOSED);
    }

    @Override
    public void start() {

    }

    private long lastTime = 0;

    @Override
    public void loop() {
        if (!ssom.ignoreGamepad)
        {
            if ( ssom.gamepad1.right_bumper)
                ssom.launcher.setVelocityRPM(3400);
            else if (ssom.gamepad1.left_bumper)
                ssom.launcher.setVelocityRPM(3400);
            else
                ssom.launcher.idle();

            // Latch: once the flywheel is ready, stay "launching" until every launch bumper is
            // released. The flywheel sits near the ready threshold and dips on each shot, so
            // re-checking raw ready every loop closed the gate and stopped the feed mid-ball.
            // Intake's launch feed uses this same flag (isLaunching). Updated before the hold
            // below so Intake always sees the current value.
            // Hive shots also wait for Motion's auto-aim (the turret is gone, so the robot turns
            // to the hive), unless no hive tags are being read: then they fire on the flywheel
            // alone and the driver aims. Flower mode doesn't aim. Once latched, the gate stays
            // open while the bumper is held; Motion keeps holding the heading in the meantime.
            // Override: if aim hasn't allowed it AIM_GRACE_MS after the flywheel got ready, fire.
            boolean launchHeld = ssom.gamepad1.right_bumper || ssom.gamepad1.left_bumper
                    || ssom.gamepad2.right_bumper || ssom.gamepad2.left_bumper;
            boolean flyReady = ssom.launcher.launchReady();
            long nowMs = System.currentTimeMillis();
            if (!launchHeld)
                readySinceMs = -1;
            else if (flyReady && readySinceMs < 0)
                readySinceMs = nowMs;
            boolean aimOk = ssom.launcher.isFlowerMode() || ssom.motion == null || ssom.motion.aimAllowsLaunch();
            boolean grace = readySinceMs >= 0 && nowMs - readySinceMs >= AIM_GRACE_MS;
            if (!launchHeld) {
                launching = false;
                graceFired = false;
            }
            else if (!launching && flyReady && (aimOk || grace)) {
                launching = true;
                graceFired = !aimOk;
            }

            // Has it been long enough to check again
            long now = System.currentTimeMillis();
            if(now - lastTime < CLEAR_MS)
                return;

            // The drive can press both launch buttons or just one
            // The code will select the closest correct position for the cam and set it
            boolean ready = launching;
            if ((ssom.gamepad1.right_bumper || ssom.gamepad2.right_bumper) && ready) {
                nectarServo.setPosition(NECTAR_OPEN);
                lastTime = now;
            }
            else
                nectarServo.setPosition(NECTAR_CLOSED);
            if ((ssom.gamepad1.left_bumper || ssom.gamepad2.left_bumper) && ready) {
                pollenServo.setPosition(POLLEN_OPEN);
                lastTime = now;
            }
            else
                pollenServo.setPosition(POLLEN_CLOSED);
            /*
            if (ssom.gamepad2.right_bumper && ready) {
                ballServo.setPosition(NECTAR_OPEN);
                lastTime = now;
            }
            else if (ssom.gamepad2.left_bumper && ready) {
                ballServo.setPosition(POLLEN_OPEN);
                lastTime = now;
            }
            else if (ssom.gamepad1.right_bumper && this.ssom.gamepad1.left_bumper && ready)
            {
                if  (ballServo.getPosition() < ALL_CLOSED)
                    ballServo.setPosition((NECTAR_POLLEN_OPEN));
                else
                    ballServo.setPosition((POLLEN_NECTAR_OPEN));
                lastTime = now;
            }
            else if (this.ssom.gamepad1.right_bumper && ready) {
                ballServo.setPosition(NECTAR_OPEN);
                lastTime = now;
            }
            else if (this.ssom.gamepad1.left_bumper && ready) {
                ballServo.setPosition(POLLEN_OPEN);
                lastTime = now;
            }
            else
                ballServo.setPosition((ALL_CLOSED));
             */
        }
    }

    @Override
    public void getTelemetry(Telemetry telemetry) {
        if((DEBUG & 2) != 0){
            //telemetry.addData("Ball Servo Position", ballServo.getPosition());
            telemetry.addData("Pollen Servo Position", pollenServo.getPosition());
            telemetry.addData("Nectar Servo Position", nectarServo.getPosition());
        }
    }

    /** True once the flywheel was ready and a launch bumper is still held (see loop). */
    public boolean isLaunching(){
        return launching;
    }

    /** True while this hold's shot was released by the aim override rather than by aim (LaunchLog). */
    public boolean isGraceFired(){
        return graceFired;
    }

    public boolean pollenOpen(){
        //double pos = ballServo.getPosition();
        //return pos == POLLEN_OPEN || pos == NECTAR_POLLEN_OPEN || pos == POLLEN_NECTAR_OPEN;
        return pollenServo.getPosition() == POLLEN_OPEN;
    }
    public boolean nectarOpen(){
        //double pos = ballServo.getPosition();
        //return pos == NECTAR_OPEN || pos == NECTAR_POLLEN_OPEN || pos == POLLEN_NECTAR_OPEN;
        return nectarServo.getPosition() == NECTAR_OPEN;
    }
    public boolean bothOpen(){
        //double pos = ballServo.getPosition();
        //return pos == NECTAR_POLLEN_OPEN || pos == POLLEN_NECTAR_OPEN;
        return pollenOpen() && nectarOpen();
    }
    public boolean bothClosed(){
        //double pos = ballServo.getPosition();
        //return pos == ALL_CLOSED;
        return !nectarOpen() && !pollenOpen();
    }

    public void allowPollen(){
        pollenServo.setPosition(POLLEN_OPEN);
        //double pos = ballServo.getPosition();
        //if (pos == NECTAR_OPEN)
        //    ballServo.setPosition(NECTAR_POLLEN_OPEN);
        //else if(pos == ALL_CLOSED)
        //    ballServo.setPosition(POLLEN_OPEN);
    }
    public void stopPollen() {
        pollenServo.setPosition(POLLEN_CLOSED);
        //double pos = ballServo.getPosition();
        //if (pos == POLLEN_OPEN)
        //    ballServo.setPosition(ALL_CLOSED);
        //else if(pos == POLLEN_NECTAR_OPEN || pos == NECTAR_POLLEN_OPEN)
        //    ballServo.setPosition(NECTAR_OPEN);
    }

    public void allowNectar(){
        nectarServo.setPosition(NECTAR_OPEN);
        //double pos = ballServo.getPosition();
        //if (pos == POLLEN_OPEN)
        //    ballServo.setPosition(POLLEN_NECTAR_OPEN);
        //else if(pos == ALL_CLOSED)
        //    ballServo.setPosition(NECTAR_OPEN);
    }

    public void stopNectar(){
        nectarServo.setPosition(NECTAR_CLOSED);
        //double pos = ballServo.getPosition();
        //if (pos == NECTAR_OPEN)
        //    ballServo.setPosition(ALL_CLOSED);
        //else if(pos == POLLEN_NECTAR_OPEN || pos == NECTAR_POLLEN_OPEN)
        //    ballServo.setPosition(NECTAR_OPEN);
    }

    public void allowAll(){
        allowPollen();
        allowNectar();
        //ballServo.setPosition(POLLEN_NECTAR_OPEN);
    }

    public void stopAll(){
        stopPollen();
        stopNectar();
        //ballServo.setPosition(ALL_CLOSED);
    }
}

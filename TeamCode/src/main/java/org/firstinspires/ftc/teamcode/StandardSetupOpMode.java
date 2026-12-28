package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.HamFollower;
import org.firstinspires.ftc.teamcode.pedro.SwerveStorage;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

@Autonomous(name = "Robot Setup Super Class", group = "Robot")
@Disabled
public class StandardSetupOpMode extends OpMode {

    // Game Definitions
    public enum COLOR {
        RED,
        BLUE
    }
    public enum POSITION {
        CLOSE,
        FAR
    }
    public static String colorToString(COLOR color)
    {
        return (color == COLOR.RED) ? "Red" : "Blue";
    }
    public static String positionToString(POSITION pos)
    {
        return (pos == POSITION.CLOSE) ? "Close" : "Far";
    }

    // Variables
    public boolean ignoreGamepad = false;
    public COLOR color = COLOR.BLUE;
    public POSITION position = POSITION.CLOSE;

    // Robot parts
    protected final ArrayList<Map.Entry<RobotPart, Integer> > partsList = new ArrayList<>();
    public Motion motion;
    public Intake intake;
    public BallStopper ballStopper;
    public Launcher launcher;
    public Eye eye;
    public Lifter lifter;

    protected ScheduledExecutorService threadPool;

    // Last exception thrown by a part loop, shown on the Driver Station by loop()
    private volatile String partError = null;

    protected List<LynxModule> allHubs;

    @Override
    public void init() {
        // 1. Get all hubs (Control Hub + Expansion Hub)
        allHubs = hardwareMap.getAll(LynxModule.class);

        // 2. Set to AUTO mode for multi-threading
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Parts
        motion = new Motion(this);
        intake = new Intake(this);
        ballStopper = new BallStopper(this);
        launcher = new Launcher(this);
        eye = new Eye(this);
        lifter = new Lifter(this);

        // Add parts to parts list
        partsList.add(Map.entry(motion, 20));
        partsList.add(Map.entry(intake, 20));
        partsList.add(Map.entry(ballStopper, 20));
        partsList.add(Map.entry(launcher, 20));
        partsList.add(Map.entry(eye, 50));
        partsList.add(Map.entry(lifter, 50));

        // Shown during INIT
        telemetry.addData("Pod zeros", SwerveStorage.zeroSource());

        // Init parts
        for (Map.Entry<RobotPart, Integer> entry : partsList) {
            entry.getKey().init();
        }

        // Setup the thread pool
        threadPool = Executors.newScheduledThreadPool(partsList.size());
    }

    @Override
    public void start(){
        // Start parts
        for (Map.Entry<RobotPart, Integer> entry : partsList) {
            entry.getKey().start();
        }

        schedulePartLoops();
    }

    /**
     * Launch the robot part loops on the thread pool.
     * A periodic task that throws is cancelled for good, so each loop is wrapped to keep going.
     */
    protected void schedulePartLoops() {
        for (Map.Entry<RobotPart, Integer> entry : partsList) {
            RobotPart part = entry.getKey();
            threadPool.scheduleWithFixedDelay(() -> runPartLoop(part), 0, entry.getValue(), TimeUnit.MILLISECONDS);
        }
    }

    private void runPartLoop(RobotPart part) {
        try {
            part.loop();
        } catch (Throwable t) {
            String message = part.getClass().getSimpleName() + ": " + t;
            // Log once per new error rather than every 20 ms
            if (!message.equals(partError)) {
                RobotLog.ee("Hamsterz", t, "%s loop threw", part.getClass().getSimpleName());
            }
            partError = message;

            // In teleop Motion drives from this loop, so the motors would keep its last power
            if (part == motion && !ignoreGamepad) {
                try {
                    motion.stop();
                } catch (Throwable ignored) {
                    // Nothing more we can do from here
                }
            }
        }
    }

    @Override
    public void loop() {
        // Clear cache on each loop, speeds up ic2/analog/digital device queries
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        String error = partError;
        if (error != null) {
            telemetry.addData("PART ERROR", error);
        }
    }

    @Override
    public void stop(){
        // Flatten the stoppers (the test op modes don't create them)
        if (ballStopper != null) {
            ballStopper.allowAll();
        }

        // Stop accepting new tasks
        threadPool.shutdown();
        try {
            // 2. Wait a reasonable time for existing tasks to terminate
            if (!threadPool.awaitTermination(500, TimeUnit.MILLISECONDS)) {
                // 3. Cancel currently executing tasks if they take too long
                threadPool.shutdownNow();
                // 4. Wait a bit longer for tasks to respond to being cancelled
                if (!threadPool.awaitTermination(500, TimeUnit.MILLISECONDS)) {
                    telemetry.addLine("Pool did not terminate!");
                    telemetry.update();
                }
            }
        } catch (InterruptedException ie) {
            // (Re-)Cancel if current thread also interrupted
            threadPool.shutdownNow();
            // Preserve interrupt status
            Thread.currentThread().interrupt();
        }

        // Stop the pods and save their angles for the next op mode, now that the part loops are done
        if (motion != null) {
            ((HamFollower) motion.follower).savePodAngles();
        }

        // Flush the launch log after the part loops have stopped writing to it
        if (launcher != null) {
            launcher.closeLog();
        }
    }

    /**
     * Method sets up this specific opmode
     * @param color color robot should use
     * @param position position robot is starting on
     * @param ignoreGamepad true to ignore gamepad input
     */
    protected void setup(COLOR color, POSITION position, boolean ignoreGamepad) {
        // Setup position and color for this opmode
        this.color = color;
        this.position = position;

        // Should we ignore the gamepad or not?
        this.ignoreGamepad = ignoreGamepad;
    }
}

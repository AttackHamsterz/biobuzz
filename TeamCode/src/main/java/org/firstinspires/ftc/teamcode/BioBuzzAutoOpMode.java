package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.HamFollower;

@Autonomous(name = "Auto: All", group = "A")
@Disabled
public class BioBuzzAutoOpMode extends AutoOpMode {

    public static final long OFF_CENTER_START = 1L;
    public static final long CENTER_START = 0L;
    public static final long DISABLE_NON_FLOWER_SHOOT = (1L << 1);
    public static final long NON_FLOWER_SHOOT = 0L;
    public static final long DISABLE_BLOCK = (1L << 2);
    public static final long BLOCK = 0L;
    public static final long VISIT_GARDEN = (1L << 3);
    public static final long VISIT_CLOSE_FLOWER = (1L << 4);
    public static final long VISIT_FAR_FLOWER = (1L << 5);
    public static final long DISABLE_FLOWER_SHOOT = (1L << 6);
    public static final long FLOWER_SHOOT = 0L;
    public static final long PARK_FAR = (1L << 7);
    public static final long PARK_NEAR = 0;
    public static final long VIA_OUTSIDE = (1L << 8);
    public static final long VIA_TUNNEL = 0;
    public static final long BLUE = (1L << 62);
    public static final long RED = 0;

    protected static final int SHOOT_MS = 2000;

    protected static final double OFF_ANGLE_SHOT_RPM = 3220.0;
    protected static final double SHOT_RPM = 3000.0;
    protected static final double FIELD_SIZE_IN = 141.5;
    protected static final double SHOT_DIST_IN = 20.0;
    //original shot distance inches was 22.0 before the go forward thing
    protected static final double PARK_DIST_IN = 5;
    protected static final double HIVE_TIP_DELAY_MS = 10000;
    protected static final double FLOWER_SHOT_DELAY_MS = 5000;

    // Pods must be zeroed before auto ends (30 s)
    public static final long ZERO_START_MS = 28000;
    public static final long ZERO_DURATION_MS = 2000;

    protected final PoseFactory poseFactory = PoseFactory.degrees();
    protected final long config;

    // Timings in MS. Read when start() builds the schedule, so anything that
    // sets them during INIT (a subclass or a Driver Station selector) takes effect.
    protected long startDelayMs = 0;    // wait before moving, to stay clear of a partner
    protected long BLOCK_WAIT_MS = 3000;  // wait at the block pose for the hive to tip

    // Settle check: how close counts as "arrived" before a mechanism acts. Pedro's follow()
    // finishes at the end of the path, while the robot is still moving, so steps that need the
    // robot stopped and aimed wait on this. Must stay above the hold deadbands (about 2.8 deg
    // heading, 0.73 in strafe) or it will always run to the timeout.
    protected double settleInches = 1.0;
    protected double settleDegrees = 4.0;
    protected long settleTimeoutMs = 1000;

    // Diagnostic pause at each point (close flower, far flower, park), so positions can be
    // checked on the field and the log has a still pose at each one. The robot holds the pose
    // while it waits. Set to 0 for match runs.
    protected long pointPauseMs = 2000;

    // How far along each drive the turn finishes (0-1). Pedro turns over this fraction of the
    // path, then holds the final heading, so the robot arrives already aimed instead of still
    // turning. 1.0 spreads the turn over the whole path (the old behavior); lower turns faster.
    protected double turnEndFraction = 0.8;

    // How far to back straight off the far flower before turning toward park. The robot's front
    // sits about 2 in from the flower there, and a rotated 18 in robot's corners reach 12.7 in
    // from its center instead of 9, so turning in place swings them into the flower. Read in
    // init(), where the back-off pose is built.
    protected double flowerBackoffInches = 5.0;

    // Starting Positions
    protected final double centerStartX = 62.0;
    protected final double centerStartY = 9.0;
    protected final double centerStartAngle = 90.0;

    protected final double offCenterStartX = 38.0;
    protected final double offCenterStartY = 9.0;
    protected final double offCenterStartAngle = 90.0;

    protected final double flowerCenterStartX = 63.5;
    protected final double flowerCenterStartY = FIELD_SIZE_IN - centerStartY;
    protected final double flowerCenterStartAngle = 270.0;

    protected final double flowerOffCenterStartX = 38.0;
    protected final double flowerOffCenterStartY = FIELD_SIZE_IN - offCenterStartY;
    protected final double flowerOffCenterStartAngle = 270.0;

    // Blocking positions to collect falls
    protected final double centerBlockX = 60.0;
    protected final double centerBlockY = 20.0;
    protected final double centerBlockAngle = 190.0;

    protected final double offCenterBlockX = 38.0;
    protected final double offCenterBlockY = 14.0;
    protected final double offCenterBlockAngle = 160.0;

    protected final double flowerCenterBlockX = 64.0;
    protected final double flowerCenterBlockY = FIELD_SIZE_IN - centerBlockY;
    protected final double flowerCenterBlockAngle = 170.0;

    protected final double flowerOffCenterBlockX = 38.0;
    protected final double flowerOffCenterBlockY = FIELD_SIZE_IN - offCenterBlockY;
    protected final double flowerOffCenterBlockAngle = 190.0;

    // Flower positions
    protected final double closeFlowerX = 15;
    protected final double closeFlowerY = 46.0;
    protected final double closeFlowerAngle = 180.0;
    protected final double closeExtraFlowerX = closeFlowerX-2;

    protected final double farFlowerX = 49.0;
    protected final double farFlowerY = 127;
    protected final double farFlowerAngle = 90.0;
    protected final double farExtraFlowerY = farFlowerY+2;

    // Positions for safe travels
    protected final double safeNonFlowerOutsideX = 34.0;
    protected final double safeNonFlowerOutsideY = 35.0;
    protected final double safeNonFlowerOutsideAngle = 90.0;

    protected final double safeNonFlowerTunnelX = 62.0;
    protected final double safeNonFlowerTunnelY = 35.0;
    protected final double safeNonFlowerTunnelAngle = 90.0;

    protected final double safeFlowerOutsideX = 34.0;
    protected final double safeFlowerOutsideY = 110.0;
    protected final double safeFlowerOutsideAngle = 90.0;

    protected final double safeFlowerTunnelX = 62.0;
    protected final double safeFlowerTunnelY = 110.0;
    protected final double safeFlowerTunnelAngle = 90.0;

    // Parking positions
    protected final double farParkX = 15;
    protected final double farParkY = 122.0;
    protected final double farParkAngle = 270.0;

    protected final double closeParkX = 15;
    protected final double closeParkY = 89.0;
    protected final double closeParkAngle = 270.0;

    // Configurable variables
    protected double shotRPM;

    // Configurable Poses
    protected Pose startPose;
    protected Pose blockPose;
    protected Pose nonFlowerShootPose;
    protected Pose nonFlowerShootPoseCloser;
    protected Pose flowerShootPose;
    protected Pose flowerShootPoseCloser;
    protected Pose nonFlowerSafeTravelPose;
    protected Pose flowerSafeTravelPose;
    protected Pose parkPose;
    protected Pose parkExtraPose;

    // Static poses
    protected Pose closeFlowerPose = poseFactory.of(closeFlowerX, closeFlowerY, closeFlowerAngle);
    protected Pose closeExtraFlowerPose = poseFactory.of(closeExtraFlowerX, closeFlowerY, closeFlowerAngle);
    protected Pose closeFlowerBackoffPose = poseFactory.of(closeFlowerX + flowerBackoffInches,closeFlowerY, closeFlowerAngle);
    protected Pose farFlowerPose = poseFactory.of(farFlowerX, farFlowerY, farFlowerAngle);
    protected Pose farExtraFlowerPose = poseFactory.of(farFlowerX, farExtraFlowerY, farFlowerAngle);
    protected Pose farFlowerBackoffPose = poseFactory.of(farFlowerX,farFlowerY - flowerBackoffInches, farFlowerAngle);

    public BioBuzzAutoOpMode(long config) {
        this.ignoreGamepad = true;
        this.config = config;
        this.color = ((BLUE & config) != 0) ? COLOR.BLUE : COLOR.RED;
    }

    // Check functions
    protected boolean offCenterStart() {
        return (OFF_CENTER_START & config) != 0;
    }
    protected boolean disableNonFlowerShoot() {
        return (DISABLE_NON_FLOWER_SHOOT & config) != 0;
    }
    protected boolean disableBlock() {
        return (DISABLE_BLOCK & config) != 0;
    }
    protected boolean visitGarden() {
        return (VISIT_GARDEN & config) != 0;
    }
    protected boolean visitCloseFlower() {
        return (VISIT_CLOSE_FLOWER & config) != 0;
    }
    protected boolean visitFarFlower() {
        return (VISIT_FAR_FLOWER & config) != 0;
    }
    protected boolean disableFlowerShoot() {
        return (DISABLE_FLOWER_SHOOT & config) != 0;
    }
    protected boolean farPark() {
        return (PARK_FAR & config) != 0;
    }
    protected boolean viaOutside() {
        return (VIA_OUTSIDE & config) != 0;
    }

    public Path fastLine(Pose currentPose, Pose nextPose, double endT){
        return line(currentPose, nextPose)
                .linear(currentPose, nextPose, endT)
                .with(
                        Constants.foresightConfig.parametricTConstraint.at(0.08),      // Trigger parametric end at t = 0.92 (default 0.025 -> t = 0.975)
                        Constants.foresightConfig.translationalConstraint.at(2.0),     // Allow 2.0 in position error (default 0.1 in)
                        Constants.foresightConfig.headingConstraint.at(Math.toRadians(5.0)), // Allow 5° heading error (default 0.4°)
                        Constants.foresightConfig.velocityConstraint.at(15.0),         // Allow moving up to 15 in/s at handoff (default 0.1 in/s)
                        Constants.foresightConfig.timeoutConstraint.at(0.0)            // Don't linger to settle once t-threshold is met (default 100 ms)
                );
    }

    // Red is on the left side when facing from the audience and contains 0,0
    // Blue is on the right side when facing from the audience and contains (144, 144)
    @Override
    public void init() {
        // Setup configurable poses
        if (offCenterStart()) {
            startPose = poseFactory.of(offCenterStartX, offCenterStartY, offCenterStartAngle);
            blockPose = poseFactory.of(offCenterBlockX, offCenterBlockY, offCenterBlockAngle);
            nonFlowerShootPose = poseFactory.of(offCenterStartX+2, offCenterStartY+SHOT_DIST_IN, 45);
            shotRPM = OFF_ANGLE_SHOT_RPM;
        } else {
            startPose = poseFactory.of(centerStartX, centerStartY, centerStartAngle);
            blockPose = poseFactory.of(centerBlockX, centerBlockY, centerBlockAngle);
            nonFlowerShootPose = poseFactory.of(centerStartX, centerStartY+SHOT_DIST_IN+2.5, centerStartAngle+5);
            shotRPM = SHOT_RPM;
        }
        if (viaOutside()){
            nonFlowerSafeTravelPose = poseFactory.of(safeNonFlowerOutsideX, safeNonFlowerOutsideY, safeNonFlowerOutsideAngle);
            flowerSafeTravelPose = poseFactory.of(safeFlowerOutsideX, safeFlowerOutsideY, safeFlowerOutsideAngle);
            flowerShootPose = poseFactory.of(flowerOffCenterStartX+2, flowerOffCenterStartY-SHOT_DIST_IN-3, -60.0);
        }else{
            nonFlowerSafeTravelPose = poseFactory.of(safeNonFlowerTunnelX, safeNonFlowerTunnelY, safeNonFlowerTunnelAngle);
            flowerSafeTravelPose = poseFactory.of(safeFlowerTunnelX, safeFlowerTunnelY, safeFlowerTunnelAngle);
            flowerShootPose = poseFactory.of(safeFlowerTunnelX, flowerCenterStartY-SHOT_DIST_IN, flowerCenterStartAngle);
        }
        if (farPark()) {
            parkPose = poseFactory.of(farParkX, farParkY, farParkAngle);
            parkExtraPose = poseFactory.of(farParkX, farParkY+PARK_DIST_IN, farParkAngle);
        } else {
            parkPose = poseFactory.of(closeParkX, closeParkY, closeParkAngle);
            parkExtraPose = poseFactory.of(closeParkX, closeParkY-PARK_DIST_IN, closeParkAngle);
        }

        // Initialize
        super.init();
        motion.follower.setPose(startPose);
    }

    protected boolean atPose(Pose target) {
        Pose p = motion.follower.pose();
        double dist = Math.hypot(p.x() - target.x(), p.y() - target.y());
        double dh = Math.toDegrees(p.heading() - target.heading());
        dh = ((dh + 180) % 360 + 360) % 360 - 180;   // wrap to -180..180
        return dist <= settleInches && Math.abs(dh) <= settleDegrees;
    }

    // Wait until arrived, or the timeout, whichever comes first
    protected Command settleAt(Pose target) {
        return race(waitUntil(() -> atPose(target)), waitMs(settleTimeoutMs));
    }

    // Step numbers, written to the run log's leg column (see AutoOpMode). Fixed per step,
    // not counted, so the same step has the same number in every config. Every drive and
    // every wait sets its own number, so each stretch of the log belongs to one step:
    //    1 = start delay                   2 = first shot (launch at the start)
    //    3 = drive to block               12 = wait at block for the hive
    //    4 = garden                        5 = drive to close flower
    //   13 = settle at close flower       14 = close flower intake (incl. extra push)
    //   15 = back off close flower         6 = drive to far flower
    //   16 = settle at far flower         17 = far flower intake (incl. extra push)
    //   10 = back off far flower          18 = drive to travel pose 1 (non-flower side)
    //   19 = drive to travel pose 2 (flower side)
    //   20 = drive to flower shoot spot   21 = flower shot (launch); both visits use 20/21
    //   23 = drive to first shoot spot (unused for now)
    //   24 = settle at flower shoot spot (flower auto only)
    //    7 = drive to park                22 = settle + pause at park
    //   99 = zeroing after park            9 = zeroing forced by the timer
    // Retired: 8 (old zeroing number, now 99), 11 (old safe tunnel waypoint).
    protected Command mark(int stepNumber) {
        return instant(() -> step = stepNumber);
    }

    @Override
    public void buildSchedule() {
        Command driveToNonFlowerShoot = lazy(() -> {
            step = 23;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = nonFlowerShootPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command driveToNonFlowerShootClose = lazy(() -> {
            Pose currentPose = motion.follower.pose();
            Pose nextPose = nonFlowerShootPoseCloser;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command driveToFlowerShoot = lazy(() -> {
            step = 20;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = flowerShootPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command driveToBlock = lazy(() -> {
            step = 3;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = blockPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command driveToCloseFlower = lazy(() -> {
            step = 5;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = closeFlowerPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, 0.05));
        });
        Command driveToCloseExtraFlower = lazy(() -> {
            Pose currentPose = motion.follower.pose();
            Pose nextPose = closeExtraFlowerPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command backOffCloseFlower = lazy(() -> {
            step = 15;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = closeFlowerBackoffPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command driveToFarFlower = lazy(() -> {
            step = 6;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = farFlowerPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, 0.05));
        });
        Command driveToFarExtraFlower = lazy(() -> {
            Pose currentPose = motion.follower.pose();
            Pose nextPose = farExtraFlowerPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command backOffFarFlower = lazy(() -> {
            step = 10;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = farFlowerBackoffPose;
            return follow(motion.follower, fastLine(currentPose, nextPose, turnEndFraction));
        });
        Command driveToPark = lazy(() -> {
            step = 7;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = parkPose;
            return follow(motion.follower, fastLine(currentPose, nextPose, turnEndFraction));
        });
        Command driveToNonFlowerTravel = lazy(() -> {
            step = 18;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = nonFlowerSafeTravelPose;
            return follow(motion.follower, fastLine(currentPose, nextPose, 0.05));
        });
        Command driveToFlowerTravel = lazy(() -> {
            step = 19;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = flowerSafeTravelPose;
            return follow(motion.follower, fastLine(currentPose, nextPose, 0.05));
        });
        Command driveToGarden = lazy(() -> {
            step = 4;
            Pose currentPose = motion.follower.pose();
            Path dynamicPath = fastLine(currentPose, closeFlowerPose, turnEndFraction);
            return follow(motion.follower, dynamicPath);
        });
        
        Command nothing = instant(() -> {});
        Command startPollenIntake = instant(() -> intake.setPollenPower(1.0));
        Command startNectarIntake = instant(() -> intake.setNectarPower(1.0));
        Command startAllIntakes = sequential(startPollenIntake, startNectarIntake);
        Command stopPollenIntake = instant(() -> intake.setPollenPower(0.0));
        Command stopNectarIntake = instant(() -> intake.setNectarPower(0.0));
        Command stopAllIntakes = sequential(stopNectarIntake,stopPollenIntake);

        Command allowPollen = instant(() -> ballStopper.allowPollen());
        Command allowNectar = instant(() -> ballStopper.allowNectar());
        Command allowAll = instant(() -> ballStopper.allowAll());
        Command stopAll = instant(()-> ballStopper.stopAll());

        Command instantFlywheel = instant(() -> launcher.setVelocityRPM(shotRPM));
        Command startFlywheel = infinite(() -> launcher.setVelocityRPM(shotRPM));
        Command standbyFlywheel = instant(() -> launcher.setVelocityRPM(0));
        Command runLauncher = startFlywheel.until(() -> launcher.launchReady());
        // Feed slower than the intake so the flywheel recovers between balls (see Intake)
        Command startPollenFeed = instant(() -> intake.setPollenPower(Intake.POLLEN_LAUNCH_POWER));
        Command launchAll = sequential(stopAllIntakes, runLauncher, allowAll, startPollenFeed, waitMs(SHOOT_MS), stopAll, stopAllIntakes, standbyFlywheel);
        Command flowerShotDelay = waitMs(FLOWER_SHOT_DELAY_MS).until(() -> eye.flowerup());

        Command zeroSwerve = race(repeat(instant(() -> ((HamFollower) motion.follower).zero()), 1000),
                waitMs(ZERO_DURATION_MS));
        Command zeroAuto = sequential(
                waitMs(ZERO_START_MS),
                instant(() -> step = 9),
                zeroSwerve);

        Command maybeNonFlowerShoot = conditional(this::disableNonFlowerShoot,
                nothing, sequential(instantFlywheel, driveToNonFlowerShoot, launchAll));
        Command maybeFlowerShoot = conditional(this::disableFlowerShoot,
                nothing,
                sequential(instantFlywheel, driveToFlowerShoot, flowerShotDelay,
                        conditional(eye::flowerup,
                                sequential(waitMs(500), launchAll),
                                nothing),
                        standbyFlywheel));

        // The extra-push drives set no step of their own, so they log under the intake step
        Command closeFlowerIntake = sequential(mark(14), startAllIntakes, race(waitMs(2500), driveToCloseExtraFlower), stopNectarIntake);
        Command farFlowerIntake = sequential(mark(17), startAllIntakes, race(waitMs(2500), driveToFarExtraFlower), stopNectarIntake);
        Command maybeBlock = conditional(this::disableBlock,
                nothing,
                sequential(
                        parallel(driveToBlock, startAllIntakes),
                        // Wait for hive to tip, either timer or fiducial reading, and wait BLOCK_WAIT_MS
                        mark(12),
                        waitMs(BLOCK_WAIT_MS),
                        stopAllIntakes));
        Command travelNonFlowerToFlower = sequential(driveToNonFlowerTravel, driveToFlowerTravel);
        Command travelFlowerToNonFlower = sequential(driveToFlowerTravel, driveToNonFlowerTravel);

        Command maybeGarden = conditional(this::visitGarden,
                driveToGarden,
                nothing);
        Command maybeCloseFlower = conditional(this::visitCloseFlower,
                // Back straight off before the travel leg turns, or the corners swing into the flower
                sequential(driveToCloseFlower, mark(13), settleAt(closeFlowerPose), closeFlowerIntake,
                        backOffCloseFlower),
                nothing);
        Command maybeFarFlower = conditional(this::visitFarFlower,
                sequential(driveToFarFlower, mark(16), settleAt(farFlowerPose), farFlowerIntake,
                        backOffFarFlower),
                nothing);
        Command CloseDriveOpposite = conditional(eye::flowerup,
                maybeFlowerShoot,
                nothing);

        Command FarDriveOpposite = conditional(eye::flowerup,
                maybeNonFlowerShoot,
                nothing);


        // The overall schedule
        schedule(
                race(
                        // No matter what we zero pod wheels before auto ends
                        zeroAuto,
                        // Normal schedule
                        sequential(
                                maybeNonFlowerShoot,
                                maybeGarden,
                                maybeCloseFlower,
                                travelNonFlowerToFlower,
                                maybeFarFlower,
                                maybeFlowerShoot,
                                driveToPark,
                                //driveToParkExtra,
                                //driveToPark,
                                stopAllIntakes,
                                zeroSwerve)));
    }
    //shoot at the beginning
    //check if it tipped or not
    //IF TIPPED: grab from close flower, travel to far, shoot far, grab from far flower, shoot far, park
    //IF NOT TIPPED: grab from close flower, shoot close, travel to far, shoot far, grab from far flower, shoot far, park
}

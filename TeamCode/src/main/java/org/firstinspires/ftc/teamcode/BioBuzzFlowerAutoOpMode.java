package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.pedro.HamFollower;

@Autonomous(name = "Auto: All", group = "A")
@Disabled
public class BioBuzzFlowerAutoOpMode extends BioBuzzAutoOpMode {
    public BioBuzzFlowerAutoOpMode(long config) {
        super(config);
    }

    // Red is on the left side when facing from the audience and contains 0,0
    // Blue is on the right side when facing from the audience and contains (144, 144)
    @Override
    public void init() {
        // Parent init
        super.init();

        // Configurable poses
        if (offCenterStart()) {
            startPose = poseFactory.of(flowerOffCenterStartX, flowerOffCenterStartY, flowerOffCenterStartAngle);
            blockPose = poseFactory.of(flowerOffCenterBlockX, flowerOffCenterBlockY, flowerOffCenterBlockAngle);
            flowerShootPose = poseFactory.of(flowerOffCenterStartX, flowerOffCenterStartY-SHOT_DIST_IN-SHOT_EXTRA_IN, -45);
            flowerShootPoseCloser = poseFactory.of(flowerOffCenterStartX, flowerOffCenterStartY-SHOT_DIST_IN-SHOT_EXTRA_IN, -45);
        } else {
            startPose = poseFactory.of(flowerCenterStartX, flowerCenterStartY, flowerCenterStartAngle);
            blockPose = poseFactory.of(flowerCenterBlockX, flowerCenterBlockY, flowerCenterBlockAngle);
            flowerShootPose = poseFactory.of(flowerCenterStartX, flowerCenterStartY-SHOT_DIST_IN-SHOT_EXTRA_IN, flowerCenterStartAngle);
            flowerShootPoseCloser = poseFactory.of(flowerCenterStartX, flowerCenterStartY-SHOT_DIST_IN-SHOT_EXTRA_IN, flowerCenterStartAngle);
        }
        if (viaOutside()){
            nonFlowerSafeTravelPose = poseFactory.of(safeNonFlowerOutsideX, safeNonFlowerOutsideY, -safeNonFlowerOutsideAngle);
            flowerSafeTravelPose = poseFactory.of(safeFlowerOutsideX, safeFlowerOutsideY, -safeFlowerOutsideAngle);
            nonFlowerShootPose = poseFactory.of(offCenterStartX, offCenterStartY+SHOT_DIST_IN, 45);
        }else{
            nonFlowerSafeTravelPose = poseFactory.of(safeNonFlowerTunnelX, safeNonFlowerTunnelY, -safeNonFlowerTunnelAngle);
            flowerSafeTravelPose = poseFactory.of(safeFlowerTunnelX, safeFlowerTunnelY, -safeFlowerTunnelAngle);
            nonFlowerShootPose = poseFactory.of(safeFlowerTunnelX, centerStartY+SHOT_DIST_IN, centerStartAngle);
        }
        if (farPark()) {
            parkPose = poseFactory.of(farParkX, farParkY, farParkAngle);
            parkExtraPose = poseFactory.of(farParkX, farParkY+PARK_DIST_IN, farParkAngle);
        } else {
            parkPose = poseFactory.of(closeParkX, closeParkY, closeParkAngle);
            parkExtraPose = poseFactory.of(closeParkX, closeParkY+PARK_DIST_IN, closeParkAngle);

        }

        // Initialize
        motion.follower.setPose(startPose);
    }

    @Override
    public void buildSchedule() {
        Command driveToFlowerShoot = lazy(() -> {
            step = 20;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = flowerShootPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command driveToFlowerShootClose = lazy(() -> {
            Pose currentPose = motion.follower.pose();
            Pose nextPose = flowerShootPoseCloser;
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
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command driveToPark = lazy(() -> {
            step = 7;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = parkPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });
        Command driveToParkExtra = lazy(() -> {
            step = 7;
            Pose currentPose = motion.follower.pose();
            Pose nextPose = parkExtraPose;
            return follow(motion.follower, line(currentPose, nextPose).linear(currentPose, nextPose, turnEndFraction));
        });

        Command nothing = instant(() -> {});
        Command startPollenIntake = instant(() -> intake.setPollenPower(1.0));
        Command startNectarIntake = instant(() -> intake.setNectarPower(1.0));
        Command startAllIntakes = sequential(startPollenIntake, startNectarIntake);
        Command stopPollenIntake = instant(() -> intake.setPollenPower(0.0));
        Command stopNectarIntake = instant(() -> intake.setNectarPower(0.0));
        Command stopAllIntakes = sequential(stopNectarIntake,stopPollenIntake);

        Command allowAll = instant(() -> ballStopper.allowAll());
        Command stopAll = instant(()-> ballStopper.stopAll());

        Command instantFlywheel = instant(() -> launcher.setVelocityRPM(SHOT_RPM));
        Command startFlywheel = infinite(() -> launcher.setVelocityRPM(SHOT_RPM));
        Command standbyFlywheel = instant(() -> launcher.setVelocityRPM(0));
        Command runLauncher = startFlywheel.until(() -> launcher.launchReady());
        // Feed slower than the intake so the flywheel recovers between balls (see Intake)
        Command startPollenFeed = instant(() -> intake.setPollenPower(Intake.POLLEN_LAUNCH_POWER));
        Command launchAll = sequential(stopAllIntakes, runLauncher, allowAll, startPollenFeed, waitMs(2000), stopAll, stopAllIntakes, standbyFlywheel);

        Command zeroSwerve = race(repeat(instant(() -> ((HamFollower) motion.follower).zero()), 1000),
                waitMs(ZERO_DURATION_MS));
        Command zeroAuto = sequential(
                waitMs(ZERO_START_MS),
                instant(() -> step = 9),
                zeroSwerve);
        Command startDelay = waitMs(HIVE_TIP_DELAY_MS).until(() -> eye.flowerup());

        Command maybeFlowerShoot = conditional(this::disableFlowerShoot,
                nothing,
                // Settle before launching: coming back from the far flower is a ~180 deg turn,
                // and on 11-29 the balls left 16-34 deg short of the shoot heading
                sequential(instantFlywheel, driveToFlowerShoot, mark(24), settleAt(flowerShootPose),
                        mark(21), parallel(driveToFlowerShootClose, launchAll)));

        // The extra-push drives set no step of their own, so they log under the intake step
        Command farFlowerIntake = sequential(mark(17), startAllIntakes, race(waitMs(3000), driveToFarExtraFlower), stopNectarIntake);
        Command maybeFarFlower = conditional(this::visitFarFlower,
                sequential(driveToFarFlower, mark(16), settleAt(farFlowerPose), farFlowerIntake,
                        backOffFarFlower),
                nothing);

        // The overall schedule
        schedule(
                race(
                        // No matter what we zero pod wheels before auto ends
                        zeroAuto,
                        // Normal schedule
                        sequential(
                                startDelay,
                                conditional(eye::flowerup,
                                        sequential(
                                            maybeFlowerShoot,
                                            maybeFarFlower,
                                            maybeFlowerShoot),
                                        driveToFlowerShootClose),

                                driveToPark,
                                //driveToParkExtra,
                                //driveToPark,
                                stopAllIntakes,
                                zeroSwerve)));
    }
}

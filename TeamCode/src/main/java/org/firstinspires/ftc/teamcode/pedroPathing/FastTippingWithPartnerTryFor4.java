package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.util.AutonomousHandoff2026;
import org.firstinspires.ftc.teamcode.util.HiveUpWait2026;
import org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026.Face;
import org.firstinspires.ftc.teamcode.logging.RobotLogging2026;
import org.firstinspires.ftc.teamcode.subsystems.AutonomousShooterRpm2026;
import org.firstinspires.ftc.teamcode.subsystems.AutonomousShotCoordinator2026;
import org.firstinspires.ftc.teamcode.subsystems.AutonomousShooterStartup2026;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.IntakeWithSensorsSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.LEDControlSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.ShotSequenceController2026;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import java.util.function.BooleanSupplier;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.extensions.pedro.FollowPath;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Coordinated fast tips, followed by an opportunistic pickup for the fourth tip.
 * Owner: BioBuzz autonomous/pathing and vision. Guide: doc/file-guides/FastTippingWithPartnerTryFor4.md.
 */
@Configurable
@Autonomous(name = "fastTippingWithPartnerTryFor4", group = "Comp")
public class FastTippingWithPartnerTryFor4 extends NextFTCOpMode {
    public static boolean USE_DISTANCE_BASED_RPM = false;
    public static boolean USE_SHOT_MAP = false;
    public static boolean USE_FIRST_SHOT_LOW_RPM_OVERRIDE = true;
    public static double CLOSE_SHOT_1_PRELOAD_RPM = 2985.0;
    public static double CLOSE_SHOT_2_FAR_RPM = 2945.0;
    public static double CLOSE_SHOT_3_CLOSE_RPM = 2933.0;
    public static double CLOSE_SHOT_3_FAR_FALLBACK_RPM = 2945.0;
    public static double CLOSE_SHOT_4_RANDOM_FAR_RPM = 2945.0;
    public static double FAR_SHOT_1_PRELOAD_RPM = 2945.0;
    // Initial estimates from the current TeleOp regression at the new nominal shot locations.
    // These literals are independent tuning handles; later regression edits do not change them.
    public static double FAR_SHOT_2_CLOSE_RPM = 2907.0;
    public static double FAR_SHOT_3_RANDOM_FAR_RPM = 2844.0;
    public static double SHOOTER_SPINUP_SECONDS = 0.0;
    public static double TURRET_AIM_MAX_WAIT_SECONDS = 0.75;
    public static double SHOT_DEPARTURE_SECONDS = 0.75;
    public static double CLOSE_HIVE_CHECK_SECONDS = 4.0;
    public static double RANDOM_FAR_HIVE_CHECK_SECONDS = 8.0;
    // Source default: park after the final FAR wait; enable only when there is time to cross back.
    public static boolean ENABLE_THIRD_TIP_RESCUE = false;
    public static double CLOSE_SHOT_4_RESCUE_CLOSE_RPM = 2933.0;
    public static double HIVE_UP_SETTLE_SECONDS = 0.10;
    public static double FAR_OPENING_UP_MAX_SECONDS = 10.0;
    public static double FAR_CLOSE_UP_DEADLINE_SECONDS = 22.0; // Since Play, not arrival.
    public static double AUTON_DURATION_SECONDS = 30.0;
    public static double PARK_TIME_REMAINING_SECONDS = 3.0;
    public static double GARDEN_INTAKE_WAIT_SECONDS = 1.0;
    public static double GARDEN_RETRY_WAIT_SECONDS = 0.5;
    public static double GARDEN_BACKUP_POWER = 0.5;
    public static double GARDEN_BACKUP_TIMEOUT_SECONDS = 1.0;
    public static double GARDEN_RETURN_TIMEOUT_SECONDS = 1.5;
    public static double GARDEN_APPROACH_TIMEOUT_SECONDS = 2.0;
    public static double GARDEN_SLOW_START = 0.75;
    public static double GARDEN_SLOW_POWER = 0.40;
    public static double FLOWERY_WAIT_SECONDS = 1.0;
    public static double FLOWER_APPROACH_TIMEOUT_SECONDS = 2.5;
    public static double FLOWER_RAISE_DELAY_SECONDS = 0.5;
    public static double RANDOM_PICKUP_TIMEOUT_SECONDS = 4.5;
    public static double RANDOM_TURN_MAX_SECONDS = 0.75;
    public static double RANDOM_TURN_TOLERANCE_DEGREES = 5.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.178, 8.75, 270);
    private final Pose gardenintakeFromClose = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseControl1 = poseFactory.of(31.5941, 24.4275, 0);
    private final Pose gardenintakeFromCloseControl2 = poseFactory.of(9.9048, 21.8446, 0);
    private final Pose gardenintakeFromCloseSegment1Start = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseSegment1End = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseSegment2Heading = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseSegment3Start = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseSegment3End = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenToFarShooting = poseFactory.of(35, 120, 117);
    private final Pose gardenToFarShootingControl1 = poseFactory.of(35, 20, 0);
    private final Pose gardenToFarShootingControl2 = poseFactory.of(35, 85, 0);
    private final Pose gardenToFarShootingSegment1Start = poseFactory.of(35, 120, 270);
    private final Pose gardenToFarShootingSegment1End = poseFactory.of(35, 120, 270);
    private final Pose gardenToFarShootingSegment2Start = poseFactory.of(35, 120, 270);
    private final Pose gardenToFarShootingSegment2End = poseFactory.of(35, 120, 117);
    private final Pose gardenToFarShootingSegment3Start = poseFactory.of(35, 120, 117);
    private final Pose gardenToFarShootingSegment3End = poseFactory.of(35, 120, 117);
    private final Pose flowerNearFromFar = poseFactory.of(13, 50, 180);
    private final Pose flowerNearFromFarControl1 = poseFactory.of(33.0104, 80.6213, 0);
    private final Pose flowerNearFromFarControl2 = poseFactory.of(36.8512, 49.0427, 0);
    private final Pose flowerNearFromFarSegment1Start = poseFactory.of(13, 50, 117);
    private final Pose flowerNearFromFarSegment1End = poseFactory.of(13, 50, 180);
    private final Pose flowerNearFromFarSegment2Heading = poseFactory.of(13, 50, 180);
    private final Pose closeShootingFromFlowerStart = poseFactory.of(13, 50, 180);
    private final Pose closeShootingFromFlower = poseFactory.of(42.924, 14.3419, 250);
    private final Pose closeShootingFromFlowerControl1 = poseFactory.of(36.8512, 30, 0);
    private final Pose randomPickupBallPath = poseFactory.of(20.8415, 126.8824, 34.7637);
    private final Pose randomPickupBallPathControl1 = poseFactory.of(9.1985, 33.5488, 0);
    private final Pose randomPickupBallPathControl2 = poseFactory.of(6.7591, 117.1081, 0);
    private final Pose randomPickupToFarShootingStart = poseFactory.of(20.8415, 126.8824, 90);
    private final Pose randomPickupToFarShooting = poseFactory.of(35, 120, 117);
    private final Pose randomPickupToFarShootingControl1 = poseFactory.of(27.6998, 128.183, 0);
    private final Pose randomPickupToFarShootingControl2 = poseFactory.of(34.6117, 125.1512, 0);
    private final Pose parkingFromFarStart = poseFactory.of(35, 120, 117);
    private final Pose parkingFromFar = poseFactory.of(13, 119, 0);

    public Path gardenintakeFromClose() {
        return Paths.curve(start, gardenintakeFromCloseControl1, gardenintakeFromCloseControl2, gardenintakeFromClose).heading(Interpolator.piecewise().until(0.5783, Interpolator.linear(gardenintakeFromCloseSegment1Start, gardenintakeFromCloseSegment1End)).until(0.8468, Interpolator.constant(gardenintakeFromCloseSegment2Heading)).until(1, Interpolator.linear(gardenintakeFromCloseSegment3Start, gardenintakeFromCloseSegment3End)));
    }

    public Path gardenToFarShooting() {
        return Paths.curve(gardenintakeFromClose, gardenToFarShootingControl1, gardenToFarShootingControl2, gardenToFarShooting).heading(Interpolator.piecewise().until(0.6752, Interpolator.linear(gardenToFarShootingSegment1Start, gardenToFarShootingSegment1End)).until(0.8376, Interpolator.linear(gardenToFarShootingSegment2Start, gardenToFarShootingSegment2End)).until(1, Interpolator.linear(gardenToFarShootingSegment3Start, gardenToFarShootingSegment3End)));
    }

    public Path flowerNearFromFar() {
        return Paths.curve(gardenToFarShooting, flowerNearFromFarControl1, flowerNearFromFarControl2, flowerNearFromFar).heading(Interpolator.piecewise().until(0.7896, Interpolator.linear(flowerNearFromFarSegment1Start, flowerNearFromFarSegment1End)).until(1, Interpolator.constant(flowerNearFromFarSegment2Heading)));
    }

    public Path closeShootingFromFlower() {
        return Paths.curve(closeShootingFromFlowerStart, closeShootingFromFlowerControl1, closeShootingFromFlower).linear(closeShootingFromFlowerStart, closeShootingFromFlower);
    }

    public Path randomPickupBallPath() {
        return Paths.curve(closeShootingFromFlower, randomPickupBallPathControl1, randomPickupBallPathControl2, randomPickupBallPath).tangent();
    }

    public Path randomPickupToFarShooting() {
        return Paths.curve(randomPickupToFarShootingStart, randomPickupToFarShootingControl1, randomPickupToFarShootingControl2, randomPickupToFarShooting).linear(randomPickupToFarShootingStart, randomPickupToFarShooting);
    }

    public Path parkingFromFar() {
        return Paths.line(parkingFromFarStart, parkingFromFar).linear(parkingFromFarStart, parkingFromFar);
    }

    private final Pose farRoleStart = poseFactory.of(62.5, 132, 90);
    private final Pose farRoleFlower = poseFactory.of(46.22, 128.8, 90);
    private final Pose farRoleFlowerControl1 = poseFactory.of(53.1205, 113.1974, 0);
    private final Pose farRoleCloseShot = poseFactory.of(61.1702, 14.5853, 273);
    private final Pose farRoleTransitControl1 = poseFactory.of(68.3998, 120.9034, 0);
    private final Pose farRoleTransitControl2 = poseFactory.of(55.0683, 48.7004, 0);
    private final Pose farRoleCloseHeading90 = poseFactory.of(61.1702, 14.5853, 90);
    private final Pose farRoleRandomPickup = poseFactory.of(57.9662, 126.4726, 90);
    private final Pose farRoleRandomControl1 = poseFactory.of(55.5065, 57.6591, 0);
    private final Pose farRoleRandomControl2 = poseFactory.of(69.2362, 126.9376, 0);
    private final Pose farRoleRandomHeading273 = poseFactory.of(57.9662, 126.4726, 273);
    private final Pose farRoleRandomHeading103 = poseFactory.of(57.9662, 126.4726, 103.686);
    private final Pose farRoleFarShot = poseFactory.of(56.9808, 125.4761, 90);
    private final Pose farRoleFarShotControl1 = poseFactory.of(57.1986, 127.0774, 0);
    private final Pose farRoleParking = poseFactory.of(13, 119, 0);
    private final Pose farRoleParkingControl1 = poseFactory.of(27.0305, 115.6652, 0);
    private final Pose farRoleParkHeading90 = poseFactory.of(13, 119, 90);

    public Path farRoleFlower() {
        return Paths.curve(farRoleStart, farRoleFlowerControl1, farRoleFlower).constant(farRoleFlower);
    }
    public Path farRoleThroughHiveToShoot() {
        return Paths.curve(farRoleFlower, farRoleTransitControl1, farRoleTransitControl2, farRoleCloseShot)
                .heading(Interpolator.piecewise().until(0.7157, Interpolator.constant(farRoleCloseHeading90))
                .until(0.7949, Interpolator.linear(farRoleCloseHeading90, farRoleCloseShot))
                .until(1, Interpolator.constant(farRoleCloseShot)));
    }
    public Path farRoleRandomPickupFromClose() {
        return Paths.curve(farRoleCloseShot, farRoleRandomControl1, farRoleRandomControl2, farRoleRandomPickup)
                .heading(Interpolator.piecewise().until(0.096, Interpolator.linear(farRoleRandomHeading273, farRoleRandomPickup))
                .until(0.9454, Interpolator.tangent).until(1, Interpolator.linear(farRoleRandomHeading103, farRoleRandomPickup)));
    }
    public Path farRoleShootingFromRandomPickup() {
        return Paths.curve(farRoleRandomPickup, farRoleFarShotControl1, farRoleFarShot).linear(farRoleRandomPickup, farRoleFarShot);
    }
    public Path farRoleParking() {
        return Paths.curve(farRoleFarShot, farRoleParkingControl1, farRoleParking)
                .heading(Interpolator.piecewise().until(1, Interpolator.linear(farRoleParkHeading90, farRoleParking)));
    }

    private final Pose gardenBackup = poseFactory.of(7.5532, 13.3203, 270);
    private final Pose closeToFarControl1 = poseFactory.of(35, 20, 0);
    private final Pose closeToFarControl2 = poseFactory.of(35, 85, 0);
    public Path gardenBackup() { return Paths.line(gardenintakeFromClose, gardenBackup).constant(gardenintakeFromClose); }
    public Path gardenReturn() { return Paths.line(gardenBackup, gardenintakeFromClose).constant(gardenintakeFromClose); }
    public Path closeToFarShooting() {
        return Paths.curve(closeShootingFromFlower, closeToFarControl1, closeToFarControl2, gardenToFarShooting)
                .linear(closeShootingFromFlower, gardenToFarShooting);
    }
    // Timeout at CLOSE: return up the known hive corridor, then use the supplied FAR parking path.
    public Path farRoleTimeoutThroughHive() {
        return Paths.curve(farRoleCloseShot, farRoleTransitControl2, farRoleTransitControl1, farRoleFarShot)
                .linear(farRoleCloseShot, farRoleFarShot);
    }

    public Path farRoleParkFromStart() {
        return Paths.line(farRoleStart, farRoleParking).linear(farRoleStart, farRoleParking);
    }

    private PathChain farOpeningParkPath;
    private PathChain gardenPath, gardenBackupPath, gardenReturnPath, gardenToFarPath;
    // Initial third-tip rescue corridor. Keep these points together for visualizer tuning.
    private final Pose randomFarToCloseRescueControl1 = poseFactory.of(35,85,0);
    private final Pose randomFarToCloseRescueControl2 = poseFactory.of(35,20,0);
    public Path randomFarToCloseRescue() {
        return Paths.curve(randomPickupToFarShooting,randomFarToCloseRescueControl1,
                randomFarToCloseRescueControl2,closeShootingFromFlower)
                .linear(randomPickupToFarShooting,closeShootingFromFlower);
    }
    private PathChain randomFarToCloseRescuePath;
    private final Pose closeWaitParkingControl = poseFactory.of(8.1788,74.5683,0);
    public Path closeWaitParking() {
        return Paths.curve(closeShootingFromFlower,closeWaitParkingControl,parkingFromFar)
                .linear(closeShootingFromFlower,parkingFromFar);
    }
    private PathChain closeWaitParkingPath;
    private PathChain nearFlowerPath, closeReturnPath, closeFallbackPath, closeRandomPickupPath, closeRandomShotPath, closeParkingPath;
    private PathChain farFlowerPath, farCloseShotPath, farRandomPickupPath, farRandomShotPath, farParkingPath, farTimeoutPath;
    private final AutonomousHandoff2026 autonHandoff = new AutonomousHandoff2026();
    private final ShotSequenceController2026 shotSequence = new ShotSequenceController2026();
    private final AutonomousShooterRpm2026 shooterRpm = new AutonomousShooterRpm2026();
    private final AutonomousShooterStartup2026 startupReady = new AutonomousShooterStartup2026();
    private final RobotLogging2026 logging = new RobotLogging2026();
    private final AutonomousShotCoordinator2026 autonomousShots = new AutonomousShotCoordinator2026(shotSequence, shooterRpm, logging);
    private final HiveUpWait2026 openingHiveWait = new HiveUpWait2026(), closeHiveWait = new HiveUpWait2026();
    private final HiveUpWait2026 randomHiveWait = new HiveUpWait2026();
    private boolean rescueSecondTip;
    private boolean startOnFarSide, autonStarted;
    private long startPressedNanos, turretAimWaitStartedNanos, stageStartNanos;
    private int loggedHiveStateChanges;
    private Command runningAutonomous;
    private enum AutonStage { READY, SPIN_UP, WAIT_FOR_HIVE, SHOOT_PRELOADS, DRIVE_TO_GARDEN, GARDEN_RETRY,
        DRIVE_TO_FLOWER, COLLECT, DRIVE_TO_SHOOT, TURN_FOR_PICKUP, RANDOM_PICKUP, SHOOT, PARK, DONE }
    private AutonStage autonStage = AutonStage.READY;
    public FastTippingWithPartnerTryFor4() {
        List<Subsystem> subsystems = new ArrayList<>();
        subsystems.add(ShooterSubsystem2026.INSTANCE);
        subsystems.add(IntakeWithSensorsSubsystem2026.INSTANCE);
        subsystems.add(LEDControlSubsystem2026.INSTANCE);
        subsystems.add(FlowerIntakeSubsystem2026.INSTANCE);
        subsystems.add(TurretSubsystem2026.INSTANCE);
        subsystems.add(HiveVisionSubsystem2026.INSTANCE);
        addComponents(new PedroComponent(Constants::createFollower),
                new SubsystemComponent(subsystems.toArray(new Subsystem[0])), BulkReadComponent.INSTANCE);
    }

    @Override public void onInit() {
        validateSettings();
        autonHandoff.reset(); openingHiveWait.reset(); closeHiveWait.reset(); randomHiveWait.reset();
        startOnFarSide = autonStarted = rescueSecondTip = false;
        autonStage = AutonStage.READY; stageStartNanos = startPressedNanos = 0L;
        GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;
        GlobalRobotData.clearAutonomousReference();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        HiveVisionSubsystem2026.INSTANCE.setRobotYSupplier(() -> PedroComponent.follower().getPose().getY());
        if (!TurretSubsystem2026.INSTANCE.usesTurretAim())
            throw new IllegalArgumentException("fastTippingWithPartnerTryFor4 requires turret MODE=TRACKING");
        TurretSubsystem2026.INSTANCE.prepareAutonomous();
        startupReady.reset(); shooterRpm.reset(openingFixedRpm(), USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
        ShooterSubsystem2026.INSTANCE.stop(); IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        FlowerIntakeSubsystem2026.INSTANCE.moveUp(); LEDControlSubsystem2026.INSTANCE.clearStagePulse();
        shotSequence.reset(); autonomousShots.prepareGateDuringInit();
        logging.registerConfigurationClass(FastTippingWithPartnerTryFor4.class);
        logging.registerConfigurationClass(AutonomousShotCoordinator2026.class);
        logging.registerConfigurationClass(AutonomousShooterStartup2026.class);
        logging.registerConfigurationClass(ShotTable.class);
        logging.registerConfigurationClass(LEDControlSubsystem2026.class);
        PedroComponent.follower().setStartingPose(start);
        buildPaths();
        LEDControlSubsystem2026.INSTANCE.beginAutonomousInit(GlobalRobotData.allianceSide);
    }

    private void buildPaths() {
        farOpeningParkPath = PedroComponent.follower().pathBuilder().addPath(farRoleParkFromStart()).build();
        gardenPath = PedroComponent.follower().pathBuilder().addPath(gardenintakeFromClose())
                .addParametricCallback(GARDEN_SLOW_START, () -> PedroComponent.follower().setMaxPowerScaling(GARDEN_SLOW_POWER)).build();
        gardenBackupPath = PedroComponent.follower().pathBuilder().addPath(gardenBackup()).build(); gardenReturnPath = PedroComponent.follower().pathBuilder().addPath(gardenReturn()).build();
        gardenToFarPath = PedroComponent.follower().pathBuilder().addPath(gardenToFarShooting()).build();
        nearFlowerPath = PedroComponent.follower().pathBuilder().addPath(flowerNearFromFar()).build(); closeReturnPath = PedroComponent.follower().pathBuilder().addPath(closeShootingFromFlower()).build();
        randomFarToCloseRescuePath = PedroComponent.follower().pathBuilder().addPath(randomFarToCloseRescue()).build();
        closeWaitParkingPath = PedroComponent.follower().pathBuilder().addPath(closeWaitParking()).build();
        closeFallbackPath = PedroComponent.follower().pathBuilder().addPath(closeToFarShooting()).build();
        closeRandomPickupPath = PedroComponent.follower().pathBuilder().addPath(randomPickupBallPath()).build(); closeRandomShotPath = PedroComponent.follower().pathBuilder().addPath(randomPickupToFarShooting()).build();
        closeParkingPath = PedroComponent.follower().pathBuilder().addPath(parkingFromFar()).build();
        farFlowerPath = PedroComponent.follower().pathBuilder().addPath(farRoleFlower()).build(); farCloseShotPath = PedroComponent.follower().pathBuilder().addPath(farRoleThroughHiveToShoot()).build();
        farRandomPickupPath = PedroComponent.follower().pathBuilder().addPath(farRoleRandomPickupFromClose()).build();
        farRandomShotPath = PedroComponent.follower().pathBuilder().addPath(farRoleShootingFromRandomPickup()).build(); farParkingPath = PedroComponent.follower().pathBuilder().addPath(farRoleParking()).build();
        farTimeoutPath = PedroComponent.follower().pathBuilder().addPath(farRoleTimeoutThroughHive()).build();
    }

    private Command autonomousSequence() { return startOnFarSide ? farStartSequence() : closeStartSequence(); }

    private Command beginOpeningSpinup() {
        return new SequentialGroup(enterStage(AutonStage.SPIN_UP), new InstantCommand(() -> {
            startupReady.start(System.nanoTime(), SHOOTER_SPINUP_SECONDS);
            shooterRpm.start(openingFixedRpm(), USE_DISTANCE_BASED_RPM, USE_SHOT_MAP,
                    PedroComponent.follower().getPose(), USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
        }));
    }

    private Command closeStartSequence() {
        return new SequentialGroup(
                beginOpeningSpinup(), waitForOpeningShooter(), enterStage(AutonStage.SHOOT_PRELOADS),
                shoot(SHOT_DEPARTURE_SECONDS, shooterRpm::finishFirstVolley),
                collectFromGarden(), enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(CLOSE_SHOT_2_FAR_RPM)), new FollowPath(gardenToFarPath),
                enterStage(AutonStage.SHOOT), shoot(SHOT_DEPARTURE_SECONDS),
                enterStage(AutonStage.DRIVE_TO_FLOWER), collectFlower(nearFlowerPath, FLOWER_APPROACH_TIMEOUT_SECONDS),
                enterStage(AutonStage.DRIVE_TO_SHOOT), new InstantCommand(() -> startShooter(CLOSE_SHOT_3_CLOSE_RPM)),
                returnFromFlower(closeReturnPath), waitForCloseUpSnapshot(),
                new IfElseCommand(this::closeHiveReady, closeShotThenRandomPickup(),
                        new IfElseCommand(() -> rescueSecondTip, closeFallbackShotAndPark(), parkCloseAfterWait())));
    }
    private Command closeShotThenRandomPickup() {
        return new SequentialGroup(enterStage(AutonStage.SHOOT), shoot(SHOT_DEPARTURE_SECONDS),
                enterStage(AutonStage.TURN_FOR_PICKUP),
                turnToHeading(() -> randomPickupBallPath().getHeadingGoal(0)),
                enterStage(AutonStage.RANDOM_PICKUP),
                // Follow the whole sweep; capacity stops the motors without cutting across its route.
                new ParallelGroup(new FollowPath(closeRandomPickupPath).endAfter(RANDOM_PICKUP_TIMEOUT_SECONDS),
                        new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward())),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(CLOSE_SHOT_4_RANDOM_FAR_RPM)),
                // Pasted tangent ends at 34.76 degrees; the next path begins at 90 degrees.
                turnToHeading(() -> randomPickupToFarShooting().getHeadingGoal(0)),
                followFromCurrent(closeRandomShotPath, () -> reanchor(randomPickupToFarShooting())),
                finishCloseRandomPickup());
    }
    private Command finishCloseRandomPickup() {
        return new IfElseCommand(() -> rescueSecondTip,
                new SequentialGroup(shootRandomPickupWhenFarUp(),parkClose()),
                new SequentialGroup(
                        enterStage(AutonStage.WAIT_FOR_HIVE),
                        HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeoutWithUpGrace(
                                "FAST_RANDOM_FAR_RESCUE_CHECK",randomHiveWait,Face.FAR,
                                () -> stageStartNanos,() -> RANDOM_FAR_HIVE_CHECK_SECONDS,
                                () -> HIVE_UP_SETTLE_SECONDS,() -> true,logging::event),
                        new IfElseCommand(this::randomHiveReady,
                                new SequentialGroup(enterStage(AutonStage.SHOOT),
                                        shoot(SHOT_DEPARTURE_SECONDS),parkClose()),
                                new IfElseCommand(this::shouldRescueThirdTip,
                                        rescueThirdTipAndPark(),parkClose()))));
    }

    private boolean shouldRescueThirdTip() {
        return ENABLE_THIRD_TIP_RESCUE && IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount()>0;
    }

    private Command rescueThirdTipAndPark() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> {
                    IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake();
                    startShooter(CLOSE_SHOT_4_RESCUE_CLOSE_RPM);
                    logging.event("FAST_THIRD_TIP_RESCUE","balls="
                            +IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount()
                            +" elapsed_s="+secondsSinceStart());
                }),
                followFromCurrent(randomFarToCloseRescuePath,() -> reanchor(randomFarToCloseRescue())),
                enterStage(AutonStage.SHOOT),
                autonomousShots.nearHelpShot(shoot(SHOT_DEPARTURE_SECONDS),this::secondsSinceStart),
                parkCloseAfterWait());
    }

    private Command closeFallbackShotAndPark() {
        return new SequentialGroup(enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(CLOSE_SHOT_3_FAR_FALLBACK_RPM)), new FollowPath(closeFallbackPath),
                enterStage(AutonStage.SHOOT), autonomousShots.farHelpShot(shoot(SHOT_DEPARTURE_SECONDS), this::secondsSinceStart), parkClose());
    }

    private Command farStartSequence() {
        return new SequentialGroup(beginOpeningSpinup(), waitForFarOpeningUp(),
                new IfElseCommand(this::openingHiveReady, farOpeningAndFlower(), parkFarFromCurrent()));
    }
    private Command farOpeningAndFlower() {
        return new SequentialGroup(waitForOpeningShooter(), enterStage(AutonStage.SHOOT_PRELOADS),
                shoot(SHOT_DEPARTURE_SECONDS, shooterRpm::finishFirstVolley),
                enterStage(AutonStage.DRIVE_TO_FLOWER),
                collectUntilFull(new SequentialGroup(new ParallelGroup(
                        new FollowPath(farFlowerPath).endAfter(FLOWER_APPROACH_TIMEOUT_SECONDS),
                        new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                        new SequentialGroup(new Delay(0.2), new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveDown()))),
                        enterStage(AutonStage.COLLECT), new Delay(FLOWERY_WAIT_SECONDS))),
                enterStage(AutonStage.DRIVE_TO_SHOOT), new InstantCommand(() -> startShooter(FAR_SHOT_2_CLOSE_RPM)),
                new ParallelGroup(followFromCurrent(farCloseShotPath, () -> reanchor(farRoleThroughHiveToShoot())), raiseFlowerAfterDelay()),
                waitForFarRoleCloseUp(),
                new IfElseCommand(this::closeHiveReady, farRoleCloseShotThenRandomPickup(), farCloseTimeoutPark()));
    }
    private Command farRoleCloseShotThenRandomPickup() {
        return new SequentialGroup(enterStage(AutonStage.SHOOT), shoot(SHOT_DEPARTURE_SECONDS),
                enterStage(AutonStage.RANDOM_PICKUP),
                new ParallelGroup(new FollowPath(farRandomPickupPath).endAfter(RANDOM_PICKUP_TIMEOUT_SECONDS),
                        new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward())),
                enterStage(AutonStage.DRIVE_TO_SHOOT), new InstantCommand(() -> startShooter(FAR_SHOT_3_RANDOM_FAR_RPM)),
                followFromCurrent(farRandomShotPath, () -> reanchor(farRoleShootingFromRandomPickup())),
                shootRandomPickupWhenFarUp(),
                enterStage(AutonStage.PARK), new FollowPath(farParkingPath), finishAutonomous());
    }
    private Command farCloseTimeoutPark() {
        return new SequentialGroup(enterStage(AutonStage.PARK),
                new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.stopAll()),
                followFromCurrent(farTimeoutPath, () -> reanchor(farRoleTimeoutThroughHive())),
                new FollowPath(farParkingPath), finishAutonomous());
    }
    private Command parkCloseAfterWait() {
        return new SequentialGroup(enterStage(AutonStage.PARK),
                followFromCurrent(closeWaitParkingPath,this::parkingFromCurrent),finishAutonomous());
    }

    private Command parkClose() {
        return new SequentialGroup(enterStage(AutonStage.PARK), new FollowPath(closeParkingPath), finishAutonomous());
    }
    private Command parkFarFromCurrent() {
        return new SequentialGroup(enterStage(AutonStage.PARK),
                followFromCurrent(farOpeningParkPath, this::parkingFromCurrent), finishAutonomous());
    }
    private Command finishAutonomous() {
        return new SequentialGroup(new WaitUntil(() -> !shotSequence.isActive()), new InstantCommand(() -> {
            ShooterSubsystem2026.INSTANCE.stop(); IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        }), enterStage(AutonStage.DONE));
    }

    private Command waitForFarOpeningUp() {
        return new SequentialGroup(enterStage(AutonStage.WAIT_FOR_HIVE),
                HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeoutWithUpGrace("FAST_FAR_OPENING", openingHiveWait, Face.FAR,
                        () -> startPressedNanos, () -> FAR_OPENING_UP_MAX_SECONDS, () -> HIVE_UP_SETTLE_SECONDS, () -> true, logging::event));
    }
    private Command waitForFarRoleCloseUp() {
        return new SequentialGroup(enterStage(AutonStage.WAIT_FOR_HIVE),
                HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeoutWithUpGrace("FAST_FAR_ROLE_CLOSE", closeHiveWait, Face.NEAR,
                        () -> startPressedNanos, () -> FAR_CLOSE_UP_DEADLINE_SECONDS, () -> HIVE_UP_SETTLE_SECONDS, () -> true, logging::event));
    }
    private Command shootRandomPickupWhenFarUp() {
        return new SequentialGroup(enterStage(AutonStage.WAIT_FOR_HIVE),
                HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeoutWithUpGrace("FAST_RANDOM_FAR", randomHiveWait, Face.FAR,
                        () -> startPressedNanos, () -> AUTON_DURATION_SECONDS - PARK_TIME_REMAINING_SECONDS,
                        () -> HIVE_UP_SETTLE_SECONDS, () -> true, logging::event),
                new IfElseCommand(this::randomHiveReady,
                        new SequentialGroup(enterStage(AutonStage.SHOOT), shoot(SHOT_DEPARTURE_SECONDS)),
                        new InstantCommand(() -> {
                            IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
                            logging.event("FAST_RANDOM_SHOT_SKIPPED", randomHiveWait.describe());
                        })));
    }
    private Command waitForCloseUpSnapshot() {
        return new Command() {
            private boolean done;
            @Override public void start() {
                done=false; autonStage=AutonStage.WAIT_FOR_HIVE; stageStartNanos=System.nanoTime();
                autonomousShots.setGatePreparationAllowed(true);
                if (rescueSecondTip)
                    closeHiveWait.startSnapshotCheckWithUpGrace(stageStartNanos,CLOSE_HIVE_CHECK_SECONDS,HIVE_UP_SETTLE_SECONDS);
                else
                    closeHiveWait.startDeadlineCheckWithUpGrace(stageStartNanos,startPressedNanos,
                            AUTON_DURATION_SECONDS-PARK_TIME_REMAINING_SECONDS,HIVE_UP_SETTLE_SECONDS,true);
                logging.event("FAST_CLOSE_HIVE_CHECK_START",closeHiveWait.describe());update();
            }
            @Override public void update() {
                if(done)return;
                HiveVisionSubsystem2026 hive=HiveVisionSubsystem2026.INSTANCE;
                closeHiveWait.update(System.nanoTime(),HiveUpWait2026.Observation.valueOf(hive.getCurrentConfirmedState(Face.NEAR).name()),hive.getConfirmedUpSinceNanos(Face.NEAR));
                if(closeHiveWait.isFinished()){done=true;logging.event("FAST_CLOSE_SHOT_ROUTE",closeHiveReady()?"CLOSE then random pickup":rescueSecondTip?"FAR help then park":"PARK without helping");}
            }
            @Override public boolean isDone(){return done;}
            @Override public void stop(boolean interrupted){done=true;if(interrupted&&closeHiveWait.isWaiting())closeHiveWait.cancel(System.nanoTime());}
        }.named("Fast CLOSE hive check");
    }
    private boolean closeHiveReady(){return closeHiveWait.getResult()==HiveUpWait2026.Result.VISION_UP_SETTLED;}
    private boolean openingHiveReady(){return openingHiveWait.getResult()==HiveUpWait2026.Result.VISION_UP_SETTLED;}
    private boolean randomHiveReady(){return randomHiveWait.getResult()==HiveUpWait2026.Result.VISION_UP_SETTLED;}

    private Command raiseFlowerAfterDelay() {
        return new SequentialGroup(new Delay(FLOWER_RAISE_DELAY_SECONDS),new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveUp()));
    }
    private Command turnToHeading(java.util.function.DoubleSupplier target) {
        return new Command() {
            private long began;private double heading;
            @Override public void start(){began=System.nanoTime();heading=target.getAsDouble();Pose p=PedroComponent.follower().getPose();
                PedroComponent.follower().holdPoint(new Pose(p.getX(),p.getY(),heading));}
            @Override public boolean isDone(){double error=heading-PedroComponent.follower().getPose().getHeading();
                return Math.abs(Math.toDegrees(Math.atan2(Math.sin(error),Math.cos(error))))<=RANDOM_TURN_TOLERANCE_DEGREES
                        || (System.nanoTime()-began)/1e9>=RANDOM_TURN_MAX_SECONDS;}
            @Override public void stop(boolean interrupted){if(interrupted)PedroComponent.follower().breakFollowing();}
        }.named("Face random pickup travel direction");
    }
    private PathChain reanchor(Path original) {
        List<Pose> p=new ArrayList<>(original.getControlPoints());p.set(0,PedroComponent.follower().getPose().copy());
        Path actual=Paths.curve(p.toArray(new Pose[0]));actual.setHeadingInterpolation(original.getHeadingInterpolator());return new PathChain(actual);
    }
    private PathChain parkingFromCurrent() {
        Pose current=PedroComponent.follower().getPose().copy();Pose destination=startOnFarSide?farRoleParking:parkingFromFar;
        List<Path> paths=new ArrayList<>();
        if(current.getX()>45 && current.getY()<110){Pose above=new Pose(68.3998,110,Math.PI/2);
            paths.add(Paths.line(current,above).linear(current,above));current=above;}
        paths.add(Paths.line(current,destination).linear(current,destination));return new PathChain(paths.toArray(new Path[0]));
    }
    private void abortForParking(){
        logging.event("AUTON_PARK_DEADLINE","elapsed_s="+secondsSinceStart()+" stage="+autonStage);
        PedroComponent.follower().breakFollowing();autonomousShots.cancel();
        ShooterSubsystem2026.INSTANCE.stop();IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        if(openingHiveWait.isWaiting())openingHiveWait.cancel(System.nanoTime());
        if(closeHiveWait.isWaiting())closeHiveWait.cancel(System.nanoTime());
        if(randomHiveWait.isWaiting())randomHiveWait.cancel(System.nanoTime());
    }
    private Command deadlinePark(){
        return new SequentialGroup(enterStage(AutonStage.PARK),
                new ParallelGroup(followFromCurrent(farParkingPath,this::parkingFromCurrent),raiseFlowerAfterDelay()),enterStage(AutonStage.DONE));
    }
    private double secondsSinceStart(){return startPressedNanos==0?0:(System.nanoTime()-startPressedNanos)/1e9;}
    private double openingFixedRpm(){return startOnFarSide?FAR_SHOT_1_PRELOAD_RPM:CLOSE_SHOT_1_PRELOAD_RPM;}
    private void updateRoleSelection(boolean up,boolean down){
        boolean selected=up?true:down?false:startOnFarSide;
        if(selected==startOnFarSide)return;
        startOnFarSide=selected;PedroComponent.follower().setStartingPose(startOnFarSide?farRoleStart:start);
        shooterRpm.reset(openingFixedRpm(),USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
    }
    private void updateRescueSelection(boolean left,boolean right) {
        if (startOnFarSide) return;
        if (left) rescueSecondTip=true;
        else if (right) rescueSecondTip=false;
    }
    private static void validateSettings(){
        AutonomousShooterRpm2026.validateFixedTargets(CLOSE_SHOT_1_PRELOAD_RPM,CLOSE_SHOT_2_FAR_RPM,CLOSE_SHOT_3_CLOSE_RPM,
                CLOSE_SHOT_3_FAR_FALLBACK_RPM,CLOSE_SHOT_4_RANDOM_FAR_RPM,FAR_SHOT_1_PRELOAD_RPM,FAR_SHOT_2_CLOSE_RPM,FAR_SHOT_3_RANDOM_FAR_RPM);
        AutonomousShooterRpm2026.validateConfiguration(USE_SHOT_MAP);AutonomousShooterStartup2026.validateConfiguration(SHOOTER_SPINUP_SECONDS);
        HiveUpWait2026.validateSettings(CLOSE_HIVE_CHECK_SECONDS,HIVE_UP_SETTLE_SECONDS);
        HiveUpWait2026.validateSettings(RANDOM_FAR_HIVE_CHECK_SECONDS,HIVE_UP_SETTLE_SECONDS);
        AutonomousShooterRpm2026.validateFixedTargets(CLOSE_SHOT_4_RESCUE_CLOSE_RPM);
        for(double value:new double[]{TURRET_AIM_MAX_WAIT_SECONDS,SHOT_DEPARTURE_SECONDS,FAR_OPENING_UP_MAX_SECONDS,FAR_CLOSE_UP_DEADLINE_SECONDS,
                GARDEN_INTAKE_WAIT_SECONDS,GARDEN_RETRY_WAIT_SECONDS,FLOWERY_WAIT_SECONDS,FLOWER_RAISE_DELAY_SECONDS})
            if(!Double.isFinite(value)||value<0)throw new IllegalArgumentException("Fast tipping waits must be finite and nonnegative");
        for(double value:new double[]{AUTON_DURATION_SECONDS,PARK_TIME_REMAINING_SECONDS,GARDEN_BACKUP_TIMEOUT_SECONDS,GARDEN_RETURN_TIMEOUT_SECONDS,
                GARDEN_APPROACH_TIMEOUT_SECONDS,FLOWER_APPROACH_TIMEOUT_SECONDS,RANDOM_PICKUP_TIMEOUT_SECONDS,RANDOM_TURN_MAX_SECONDS,RANDOM_TURN_TOLERANCE_DEGREES})
            if(!Double.isFinite(value)||value<=0)throw new IllegalArgumentException("Fast tipping path/turn/deadline settings must be positive and finite");
        if(PARK_TIME_REMAINING_SECONDS>=AUTON_DURATION_SECONDS || FAR_CLOSE_UP_DEADLINE_SECONDS>AUTON_DURATION_SECONDS-PARK_TIME_REMAINING_SECONDS)
            throw new IllegalArgumentException("Hive deadline must leave the configured parking reserve");
        for(double power:new double[]{GARDEN_BACKUP_POWER,GARDEN_SLOW_POWER})if(!Double.isFinite(power)||power<=0||power>1)
            throw new IllegalArgumentException("Garden powers must be >0..1");
        if(!Double.isFinite(GARDEN_SLOW_START)||GARDEN_SLOW_START<0||GARDEN_SLOW_START>1)
            throw new IllegalArgumentException("Garden slow start must be 0..1");
    }
    private static final class PoseFactory {
        private static PoseFactory degrees() {
            return new PoseFactory();
        }

        private Pose of(double x, double y, double headingDegrees) {
            return new Pose(x, y, Math.toRadians(headingDegrees));
        }

        private Pose of(double x, double y) {
            return new Pose(x, y);
        }
    }

    /**
     * Temporary Pedro 2 compatibility wrapper for path methods exported by the
     * Pedro 3 visualizer. Delete this class and curve()/line() when upgrading.
     */
    private static final class CompatiblePath extends Path {
        private CompatiblePath(BezierCurve curve) {
            super(curve);
        }

        private CompatiblePath(BezierLine line) {
            super(line);
        }

        private CompatiblePath linear(Pose startPose, Pose endPose) {
            setLinearHeadingInterpolation(
                    startPose.getHeading(),
                    endPose.getHeading()
            );
            return this;
        }

        private CompatiblePath reverseTangent() {
            setTangentHeadingInterpolation();
            reverseHeadingInterpolation();
            return this;
        }

        private CompatiblePath tangent() {
            setTangentHeadingInterpolation();
            return this;
        }

        private CompatiblePath constant(Pose headingPose) {
            setConstantHeadingInterpolation(headingPose.getHeading());
            return this;
        }

        private CompatiblePath heading(HeadingInterpolator interpolator) {
            setHeadingInterpolation(interpolator);
            return this;
        }

        private CompatiblePath heading(Interpolator.Piecewise piecewise) {
            return heading(piecewise.build());
        }
    }

    /**
     * Temporary Pedro 2 compatibility wrapper for the visualizer's Pedro 3
     * heading syntax. Each piecewise segment runs from the previous until()
     * value to its own, and its interpolator spans that segment's 0-1 range.
     * Delete this class when upgrading to Pedro 3.
     */
    private static final class Interpolator {
        // The visualizer writes both Interpolator.tangent and Interpolator.tangent().
        private static final HeadingInterpolator tangent = HeadingInterpolator.tangent;

        private static HeadingInterpolator linear(Pose startPose, Pose endPose) {
            return HeadingInterpolator.linear(
                    startPose.getHeading(),
                    endPose.getHeading()
            );
        }

        private static HeadingInterpolator constant(Pose headingPose) {
            return HeadingInterpolator.constant(headingPose.getHeading());
        }

        private static HeadingInterpolator tangent() {
            return HeadingInterpolator.tangent;
        }

        private static Piecewise piecewise() {
            return new Piecewise();
        }

        private static final class Piecewise {
            private final List<HeadingInterpolator.PiecewiseNode> nodes =
                    new ArrayList<>();
            private double segmentStartT = 0.0;

            private Piecewise until(double segmentEndT, HeadingInterpolator interpolator) {
                nodes.add(new HeadingInterpolator.PiecewiseNode(
                        segmentStartT,
                        segmentEndT,
                        interpolator
                ));
                segmentStartT = segmentEndT;
                return this;
            }

            private HeadingInterpolator build() {
                return HeadingInterpolator.piecewise(
                        nodes.toArray(new HeadingInterpolator.PiecewiseNode[0])
                );
            }
        }
    }

    /** Lets visualizer exports that call Paths.curve()/Paths.line() paste in unchanged. */
    private static final class Paths {
        private static CompatiblePath curve(Pose... controlPoints) {
            return new CompatiblePath(new BezierCurve(controlPoints));
        }

        private static CompatiblePath line(Pose startPose, Pose endPose) {
            return new CompatiblePath(new BezierLine(startPose, endPose));
        }
    }

    private static CompatiblePath curve(Pose... controlPoints) {
        return Paths.curve(controlPoints);
    }

    private static CompatiblePath line(Pose startPose, Pose endPose) {
        return Paths.line(startPose, endPose);
    }

    /** Same fresh-sample RPM gate and timeout as the original close autonomous. */
    private Command waitForOpeningShooter() {
        return new SequentialGroup(
                new WaitUntil(startupReady::isFinished),
                new InstantCommand(() -> {
                    startupReady.complete();
                    logging.event("SHOOTER_STARTUP_GATE",
                            startupReady.getResult() + " elapsed_s="
                                    + startupReady.getElapsedSeconds(System.nanoTime()));
                })
        );
    }

    private Command collectFromGarden() {
        return collectUntilFull(new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_GARDEN),
                new ParallelGroup(
                        new FollowPath(gardenPath).endAfter(GARDEN_APPROACH_TIMEOUT_SECONDS),
                        new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward())),
                enterStage(AutonStage.COLLECT),
                new Delay(GARDEN_INTAKE_WAIT_SECONDS),
                new IfElseCommand(
                        () -> IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount() < 4,
                        new SequentialGroup(
                                enterStage(AutonStage.GARDEN_RETRY),
                                new FollowPath(gardenBackupPath, true, GARDEN_BACKUP_POWER)
                                        .endAfter(GARDEN_BACKUP_TIMEOUT_SECONDS),
                                new FollowPath(gardenReturnPath, true, GARDEN_SLOW_POWER)
                                        .endAfter(GARDEN_RETURN_TIMEOUT_SECONDS),
                                new Delay(GARDEN_RETRY_WAIT_SECONDS)))
        ));
    }

    private Command collectFlower(PathChain path, double timeoutSeconds) {
        Command drive = new FollowPath(path);
        if (Double.isFinite(timeoutSeconds)) drive = drive.endAfter(timeoutSeconds);
        return collectUntilFull(new SequentialGroup(
                new ParallelGroup(drive,
                        new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                        new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveDown())),
                enterStage(AutonStage.COLLECT), new Delay(FLOWERY_WAIT_SECONDS)));
    }

    private void updateTurretAim(Pose pose) {
        // Map mode shares calibrated rows, but never inherits TeleOp's manual tuning override.
        double aimX, aimY;
        if (USE_SHOT_MAP) {
            aimX = AutonomousShooterRpm2026.shotMapAimX(pose);
            aimY = AutonomousShooterRpm2026.shotMapAimY(pose);
        } else {
            Pickles2026Teleop.ShotSettings shot = Pickles2026Teleop.calculateShotSettings(pose);
            aimX = shot.aimX;
            aimY = shot.aimY;
        }
        if (autonStarted) TurretSubsystem2026.INSTANCE.aimAt(
                aimX, aimY, pose.getX(), pose.getY(), pose.getHeading());
        logging.setShotContext(aimX, aimY, autonStarted, shotSequence.isActive(),
                TurretSubsystem2026.INSTANCE.isAimAligned());
    }

    private Command collectUntilFull(Command collection) {
        return IntakeWithSensorsSubsystem2026.INSTANCE.collectUntilFull(collection, () -> {
            // A timed-out FollowPath may still be active while its subsequent Delay runs.
            PedroComponent.follower().breakFollowing();
            logging.event("COLLECTION_FULL_EXIT", "stage=" + autonStage + " balls=4");
        });
    }

    private Command shoot(double departureDelayFromFeedStartSeconds) {
        return shoot(departureDelayFromFeedStartSeconds, () -> {});
    }

    private Command shoot(double departureDelayFromFeedStartSeconds, Runnable afterFeed) {
        return autonomousShots.shoot(departureDelayFromFeedStartSeconds, afterFeed,
                () -> TurretSubsystem2026.INSTANCE.canShoot()
                        && (TurretSubsystem2026.INSTANCE.isAimAligned()
                        || (System.nanoTime() - turretAimWaitStartedNanos) / 1e9 >= TURRET_AIM_MAX_WAIT_SECONDS),
                () -> turretAimWaitStartedNanos = System.nanoTime(),
                () -> logging.event("AUTON_TURRET_AIM",
                        TurretSubsystem2026.INSTANCE.isAimAligned() ? "ALIGNED" : "TIMEOUT_FEED_ANYWAY"));
    }

    private void startShooter(double fixedRpm) {
        shooterRpm.start(fixedRpm, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, PedroComponent.follower().getPose());
    }

    private Command enterStage(AutonStage stage) {
        return new InstantCommand(() -> {
            // This indicates command progression, not verified physical arrival.
            autonStage = stage;
            autonomousShots.setGatePreparationAllowed(stage == AutonStage.READY
                    || stage == AutonStage.SPIN_UP
                    || stage == AutonStage.SHOOT_PRELOADS
                    || stage == AutonStage.SHOOT || stage == AutonStage.WAIT_FOR_HIVE);
            stageStartNanos = System.nanoTime();
            LEDControlSubsystem2026.INSTANCE.signalStageChange();
        });
    }

    private Command followFromCurrent(PathChain nominalPath, Supplier<PathChain> actualPath) {
        return new Command() {
            private Command following;
            @Override public void start() {
                following = new FollowPath(actualPath.get());
                following.start();
            }
            @Override public void update() { following.update(); }
            @Override public boolean isDone() { return following != null && following.isDone(); }
            @Override public void stop(boolean interrupted) {
                if (following != null) following.stop(interrupted);
            }
        };
    }

    private Command returnFromFlower(PathChain path){return new ParallelGroup(new FollowPath(path),raiseFlowerAfterDelay());}
    static final class ParkDeadlineCommand extends Command {
        private final Command routine;
        private final Supplier<Command> parking;
        private final BooleanSupplier deadline;
        private final Runnable abort;
        private Command active;
        private boolean switched, done;

        ParkDeadlineCommand(Command routine, Supplier<Command> parking, BooleanSupplier deadline, Runnable abort) {
            this.routine = routine;
            this.parking = parking;
            this.deadline = deadline;
            this.abort = abort;
            addRequirements(routine.getRequirements());
            setInterruptible(routine.getInterruptible());
        }

        @Override public void start() {
            done = switched = false;
            active = null;
            if (!switchIfDue()) {
                active = routine;
                active.start();
            }
        }

        private boolean switchIfDue() {
            if (switched || !deadline.getAsBoolean()) return false;
            switched = true;
            if (active != null) active.stop(true);
            abort.run();
            active = parking.get(); // Capture actual pose only after cancelling the old follower.
            active.start();
            return true;
        }

        @Override public void update() {
            if (done) return;
            // Check before advancing: the timed-out routine cannot start one last shot/path.
            switchIfDue();
            active.update();
            if (active.isDone()) {
                active.stop(false);
                active = null;
                done = true;
            }
        }

        @Override public boolean isDone() { return done; }
        @Override public void stop(boolean interrupted) {
            if (done) return;
            done = true;
            if (active != null) active.stop(interrupted);
            active = null;
        }
    }

    @Override public void onWaitForStart(){
        autonomousShots.prepareGateDuringInit();updateRoleSelection(gamepad1.dpad_up,gamepad1.dpad_down);
        updateRescueSelection(gamepad1.dpad_left,gamepad1.dpad_right);
        if(gamepad1.x)GlobalRobotData.allianceSide=GlobalRobotData.COLOR.BLUE;
        else if(gamepad1.b)GlobalRobotData.allianceSide=GlobalRobotData.COLOR.RED;
        LEDControlSubsystem2026.INSTANCE.updateAutonomousInit(GlobalRobotData.allianceSide,HiveVisionSubsystem2026.INSTANCE.isCameraCommunicating());
        telemetry.clearAll();
        telemetry.addData("Start (dpad DOWN = Close / UP = Far)",startOnFarSide?"2nd Tip / FAR":"1st Tip / CLOSE");
        if (!startOnFarSide)
            telemetry.addData("Tip 2 rescue (LEFT = us / RIGHT = partner)",rescueSecondTip
                    ? "WE HELP after CLOSE timeout" : "PARTNER HELPS; wait for CLOSE UP until parking deadline");
        telemetry.addLine("");
        telemetry.addData("<b>Alliance (X = BLUE, B = RED)</b>",GlobalRobotData.allianceSide);
        telemetry.addLine("");
        telemetry.addLine("<i>Hello Pickle of the robot</i>");
        telemetry.addLine("<i>This is an Mr. Todone Speaking,</i>");
        telemetry.addLine("----------------------------------------------");
        telemetry.addLine(GlobalRobotData.allianceSide==GlobalRobotData.COLOR.BLUE
                ?"<b><font color='blue'>Favorite fruit: Blueberries!!! (Blue)</font></b>"
                :"<b><font color='red'>Favorite fruit: Raspberries!!! (Red)</font></b>");
        telemetry.addLine("");
        telemetry.addData("Plan",startOnFarSide
                ?"FAR UP/preloads -> far flower -> CLOSE UP/shot -> random pickup/FAR UP/shot -> park; timeout parks"
                :rescueSecondTip
                ?"CLOSE preloads -> garden/FAR -> near flower/CLOSE check -> random pickup/FAR UP/shot -> park; help FAR parks"
                :"CLOSE preloads -> garden/FAR -> near flower -> wait CLOSE UP -> random pickup -> FAR UP/shot -> park"
                        +(ENABLE_THIRD_TIP_RESCUE?"; no FAR UP: balls/CLOSE rescue":"; no FAR UP: park"));
        telemetry.addLine("");
        telemetry.addData("Far-start CLOSE UP cutoff","%.1f sec after Play",FAR_CLOSE_UP_DEADLINE_SECONDS);
        telemetry.addData("Fixed CLOSE-role RPMs","%.0f / %.0f / %.0f / %.0f; help %.0f",CLOSE_SHOT_1_PRELOAD_RPM,
                CLOSE_SHOT_2_FAR_RPM,CLOSE_SHOT_3_CLOSE_RPM,CLOSE_SHOT_4_RANDOM_FAR_RPM,CLOSE_SHOT_3_FAR_FALLBACK_RPM);
        telemetry.addData("Fixed FAR-role RPMs","%.0f / %.0f / %.0f",FAR_SHOT_1_PRELOAD_RPM,FAR_SHOT_2_CLOSE_RPM,FAR_SHOT_3_RANDOM_FAR_RPM);
        Pose pose=PedroComponent.follower().getPose();
        telemetry.addData("Starting pose","%.3f, %.3f, %.1f deg",pose.getX(),pose.getY(),Math.toDegrees(pose.getHeading()));
        shooterRpm.addTelemetry(telemetry,USE_DISTANCE_BASED_RPM,USE_SHOT_MAP,pose);
        HiveVisionSubsystem2026.INSTANCE.addTelemetry(telemetry);TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);telemetry.update();
    }
    @Override public void onStartButtonPressed(){
        LEDControlSubsystem2026.INSTANCE.endAutonomousInit();
        startPressedNanos=System.nanoTime();autonStarted=true;loggedHiveStateChanges=-1;
        logging.start(getClass().getSimpleName(),"AUTO",shotSequence,true);
        logging.event("FAST_TIP_PLAN","start_far="+startOnFarSide+" rescue_second_tip="+rescueSecondTip
                +" third_tip_rescue="+ENABLE_THIRD_TIP_RESCUE
                +" close_up_deadline_s="+FAR_CLOSE_UP_DEADLINE_SECONDS);
        updateTurretAim(PedroComponent.follower().getPose());
        runningAutonomous=new ParkDeadlineCommand(autonomousSequence(),this::deadlinePark,
                () -> autonStage!=AutonStage.PARK && autonStage!=AutonStage.DONE
                        && secondsSinceStart()>=AUTON_DURATION_SECONDS-PARK_TIME_REMAINING_SECONDS,this::abortForParking);
        runningAutonomous.schedule();
    }
    @Override public void onUpdate(){
        Pose pose=PedroComponent.follower().getPose();
        autonHandoff.capture(pose,IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount(),TurretSubsystem2026.INSTANCE.getLoggingController().snapshot());
        updateTurretAim(pose);shooterRpm.update(USE_DISTANCE_BASED_RPM,USE_SHOT_MAP,pose);
        ShooterSubsystem2026 shooter=ShooterSubsystem2026.INSTANCE;
        startupReady.update(System.nanoTime(),shooter.getControlSampleNanos(),shooter.getMeasuredFlywheelRpm(),shooter.getTargetFlywheelRpm(),shooter.isEnabled());
        autonomousShots.updateGatePreparation(PedroComponent.follower().getVelocity().getXComponent(),PedroComponent.follower().getVelocity().getYComponent(),
                Math.toDegrees(PedroComponent.follower().getPoseTracker().getAngularVelocity()));
        shotSequence.update();autonomousShots.update();
        HiveVisionSubsystem2026 hive=HiveVisionSubsystem2026.INSTANCE;
        logging.update(pose,PedroComponent.follower(),autonStage.name(),startOnFarSide?"FAST_FAR_START":rescueSecondTip?"FAST_CLOSE_START_WE_RESCUE":"FAST_CLOSE_START_PARTNER_RESCUES",shooterRpm.getMode(USE_DISTANCE_BASED_RPM,USE_SHOT_MAP,pose));
        if(hive.getStateChangeCount()!=loggedHiveStateChanges){loggedHiveStateChanges=hive.getStateChangeCount();logging.event("HIVE_STATE",hive.describe());}
        telemetry.clearAll();telemetry.addData("Stage",autonStage);telemetry.addData("Elapsed","%.2f sec",secondsSinceStart());
        telemetry.addData("Ball count",IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount());
        telemetry.addData("Opening / CLOSE hive wait","%s / %s",openingHiveWait.getResult(),closeHiveWait.getResult());
        telemetry.addData("Random pickup FAR hive wait",randomHiveWait.getResult());
        logging.addTelemetry(telemetry);shooterRpm.addTelemetry(telemetry,USE_DISTANCE_BASED_RPM,USE_SHOT_MAP,pose);
        hive.addTelemetry(telemetry);TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);telemetry.update();
    }
    @Override public void onStop(){
        LEDControlSubsystem2026.INSTANCE.endAutonomousInit();
        if(runningAutonomous!=null)runningAutonomous.cancel();
        if(openingHiveWait.isWaiting())openingHiveWait.cancel(System.nanoTime());
        if(closeHiveWait.isWaiting())closeHiveWait.cancel(System.nanoTime());
        if(randomHiveWait.isWaiting())randomHiveWait.cancel(System.nanoTime());
        HiveVisionSubsystem2026.INSTANCE.setClearHiveView(false);
        if(autonStarted){autonHandoff.publish();logging.event("AUTON_HANDOFF",autonHandoff.describe());}
        logging.stop();autonomousShots.cancel();ShooterSubsystem2026.INSTANCE.stop();IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        LEDControlSubsystem2026.INSTANCE.clearStagePulse();TurretSubsystem2026.INSTANCE.stop();HiveVisionSubsystem2026.INSTANCE.stop();super.onStop();
    }
}

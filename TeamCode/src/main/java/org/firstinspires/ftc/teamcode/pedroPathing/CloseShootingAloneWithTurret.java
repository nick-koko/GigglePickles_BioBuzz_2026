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
 * Garden-first close autonomous with a rear-zero tracking turret.
 * Owner: BioBuzz autonomous/pathing. Guide: doc/file-guides/CloseShootingAloneWithTurret.md.
 */
@Configurable
@Autonomous(name = "Start Close Alone With Turret", group = "Comp")
public class CloseShootingAloneWithTurret extends NextFTCOpMode {
    private final AutonomousHandoff2026 autonHandoff = new AutonomousHandoff2026();

    // Bounded alignment wait; encoder fallback can still shoot using servo commands.
    public static double TURRET_AIM_MAX_WAIT_SECONDS = 0.75;
    public static double GARDEN_INTAKE_WAIT_SECONDS = 1.0;
    public static double GARDEN_RETRY_WAIT_SECONDS = 0.5;
    public static double GARDEN_BACKUP_POWER = 0.5;
    public static double GARDEN_BACKUP_TIMEOUT_SECONDS = 1.0;
    public static double GARDEN_RETURN_TIMEOUT_SECONDS = 1.5;
    public static boolean DEFAULT_USE_LIMELIGHT = true;
    // Check the NEAR face only after reaching the final CLOSE shooting spot.
    public static double LAST_SHOT_CLOSE_HIVE_MAX_WAIT_SECONDS = 0.5;
    public static double LAST_SHOT_CLOSE_HIVE_UP_SETTLE_SECONDS = 0.10;

    // False preserves the tested fixed targets. True follows TeleOp's live regression/targets.
    public static boolean USE_DISTANCE_BASED_RPM = false;
    // Shared TeleOp RPM/feed map takes priority over regression; independent of ShotTable.ENABLED.
    public static boolean USE_SHOT_MAP = false;
    // Hold this opmode's preload RPM through spin-up and the first volley, even in regression mode.
    public static boolean USE_FIRST_SHOT_LOW_RPM_OVERRIDE = true;

    // Independent fixed RPMs for this opmode, numbered by volley (including preloads).
    // Used when map/regression is off, and as each volley's fixed fallback.
    public static double SHOT_1_PRELOAD_RPM = 2985.0;
    public static double SHOT_2_FAR_RPM = 2945.0;
    public static double SHOT_3_FAR_RPM = 2945.0;
    public static double SHOT_4_FAR_RPM = 2945.0;
    public static double SHOT_4_CLOSE_RPM = 2933.0;
    // Three Tip Alone only: FarWithPartner's pickup-position target, then the extra CLOSE volley.
    public static double THREE_TIP_SHOT_3_FAR_FLOWER_RPM = 2923.0;
    public static double THREE_TIP_SHOT_5_CLOSE_RPM = 2933.0;
    public static double PARTNER_PICKUP_APPROACH_TIMEOUT_SECONDS = 4.5;
    public static double PARTNER_PICKUP_WAIT_SECONDS = 1.0;
    // Pedro callbacks use distance completion, not the heading interpolator's Bezier t.
    public static double PARTNER_PICKUP_SLOW_START = 0.75;
    public static double PARTNER_PICKUP_SLOW_POWER = 0.40;
    // Optional minimum wait from shooter start, alongside RPM readiness.
    public static double SHOOTER_SPINUP_SECONDS = 0.0;
    public static double FLOWERY_WAIT_SECONDS = 1.0;
    // Maximum time for the full garden approach; the collection wait still follows.
    public static double GARDEN_APPROACH_TIMEOUT_SECONDS = 2.0;
    public static double GARDEN_SLOW_START = 0.75;
    public static double GARDEN_SLOW_POWER = 0.40;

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
    private final Pose flowerFar = poseFactory.of(46.22, 128.8, 90);
    private final Pose flowerFarControl1 = poseFactory.of(46.8042, 101.17, 0);
    private final Pose flowerFarSegment1Start = poseFactory.of(46.22, 128.8, 117);
    private final Pose flowerFarSegment1End = poseFactory.of(46.22, 128.8, 90);
    private final Pose flowerFarSegment2Heading = poseFactory.of(46.22, 128.8, 90);
    private final Pose farShootingFromFlower = poseFactory.of(35, 120, 117);
    private final Pose farShootingFromFlowerControl1 = poseFactory.of(43.4511, 114.4166, 0);
    private final Pose farShootingFromFlowerSegment1Heading = poseFactory.of(35, 120, 90);
    private final Pose farShootingFromFlowerSegment2Start = poseFactory.of(35, 120, 90);
    private final Pose farShootingFromFlowerSegment2End = poseFactory.of(35, 120, 117);
    private final Pose flowerNearFromFar = poseFactory.of(12.5, 50.0, 180);
    private final Pose flowerNearFromFarControl1 = poseFactory.of(33.0104, 80.6213, 0);
    private final Pose flowerNearFromFarControl2 = poseFactory.of(36.8512, 49.0427, 0);
    private final Pose flowerNearFromFarSegment1Start = poseFactory.of(12.5, 50.0, 117);
    private final Pose flowerNearFromFarSegment1End = poseFactory.of(12.5, 50.0, 180);
    private final Pose flowerNearFromFarSegment2Heading = poseFactory.of(12.5, 50.0, 180);
    private final Pose closeShootingFromFlowerStart = poseFactory.of(12.5, 50.0, 180);
    private final Pose closeShootingFromFlower = poseFactory.of(42.924, 14.3419, 250);
    private final Pose closeShootingFromFlowerControl1 = poseFactory.of(36.8512, 30, 0);
    private final Pose parkingStart = poseFactory.of(42.924, 14.3419, 250);
    private final Pose parking = poseFactory.of(13, 95.3931, 0);
    private final Pose parkingControl1 = poseFactory.of(8.1788, 74.5683, 0);

    public Path gardenintakeFromClose() {
        return Paths.curve(start, gardenintakeFromCloseControl1, gardenintakeFromCloseControl2, gardenintakeFromClose).heading(Interpolator.piecewise().until(0.5783, Interpolator.linear(gardenintakeFromCloseSegment1Start, gardenintakeFromCloseSegment1End)).until(0.8468, Interpolator.constant(gardenintakeFromCloseSegment2Heading)).until(1, Interpolator.linear(gardenintakeFromCloseSegment3Start, gardenintakeFromCloseSegment3End)));
    }

    public Path gardenToFarShooting() {
        return Paths.curve(gardenintakeFromClose, gardenToFarShootingControl1, gardenToFarShootingControl2, gardenToFarShooting).heading(Interpolator.piecewise().until(0.6752, Interpolator.linear(gardenToFarShootingSegment1Start, gardenToFarShootingSegment1End)).until(0.8376, Interpolator.linear(gardenToFarShootingSegment2Start, gardenToFarShootingSegment2End)).until(1, Interpolator.linear(gardenToFarShootingSegment3Start, gardenToFarShootingSegment3End)));
    }

    public Path flowerFar() {
        return Paths.curve(gardenToFarShooting, flowerFarControl1, flowerFar).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(flowerFarSegment1Start, flowerFarSegment1End)).until(1, Interpolator.constant(flowerFarSegment2Heading)));
    }

    public Path farShootingFromFlower() {
        return Paths.curve(flowerFar, farShootingFromFlowerControl1, farShootingFromFlower).heading(Interpolator.piecewise().until(0.1646, Interpolator.constant(farShootingFromFlowerSegment1Heading)).until(1, Interpolator.linear(farShootingFromFlowerSegment2Start, farShootingFromFlowerSegment2End)));
    }

    public Path flowerNearFromFar() {
        return Paths.curve(farShootingFromFlower, flowerNearFromFarControl1, flowerNearFromFarControl2, flowerNearFromFar).heading(Interpolator.piecewise().until(0.7896, Interpolator.linear(flowerNearFromFarSegment1Start, flowerNearFromFarSegment1End)).until(1, Interpolator.constant(flowerNearFromFarSegment2Heading)));
    }

    public Path closeShootingFromFlower() {
        return Paths.curve(closeShootingFromFlowerStart, closeShootingFromFlowerControl1, closeShootingFromFlower).linear(closeShootingFromFlowerStart, closeShootingFromFlower);
    }

    public Path parking() {
        return Paths.curve(parkingStart, parkingControl1, parking).linear(parkingStart, parking);
    }

    // Three Tip Alone geometry. Keep the standard route's points above independent.
    // Reuse CloseWithPartner's near-flower approach after shooting from CLOSE.
    private final Pose threeTipNearControl1 = poseFactory.of(48.1286, 20.3037, 0);
    private final Pose threeTipNearControl2 = poseFactory.of(36.8512, 49.0427, 0);
    private final Pose threeTipNearFlower = poseFactory.of(13, 45.633, 180);
    private final Pose threeTipNearHeadingStart = poseFactory.of(13, 45.633, 250);
    private final Pose farPartnerPickup = poseFactory.of(17.9992, 131.6677, 0);
    private final Pose farPartnerPickupControl1 = poseFactory.of(36.9429, 105.9457, 0);
    private final Pose farPartnerPickupControl2 = poseFactory.of(34.7579, 135.92, 0);
    private final Pose farPartnerPickupSegment1Start = poseFactory.of(17.9992, 131.6677, 90);
    private final Pose farPartnerPickupSegment1End = poseFactory.of(17.9992, 131.6677, 20);
    private final Pose farPartnerPickupSegment2Heading = poseFactory.of(17.9992, 131.6677, 20);
    private final Pose farPartnerPickupSegment3Start = poseFactory.of(17.9992, 131.6677, 20);
    private final Pose farPartnerPickupSegment3End = poseFactory.of(17.9992, 131.6677, 0);
    private final Pose farPartnerPickupSegment4Heading = poseFactory.of(17.9992, 131.6677, 0);
    private final Pose closeShootingFromPartnerPickup = poseFactory.of(42.92, 14.34, 250);
    private final Pose closeShootingFromPartnerPickupControl1 = poseFactory.of(45.3478, 133.6692, 0);
    private final Pose closeShootingFromPartnerPickupControl2 = poseFactory.of(17.2035, 44.4339, 0);
    private final Pose closeShootingFromPartnerPickupSegment1Heading = poseFactory.of(42.92, 14.34, 0);
    private final Pose closeShootingFromPartnerPickupSegment2Start = poseFactory.of(42.92, 14.34, 0);
    private final Pose closeShootingFromPartnerPickupSegment2End = poseFactory.of(42.92, 14.34, 270);
    private final Pose closeShootingFromPartnerPickupSegment3Start = poseFactory.of(42.92, 14.34, 270);
    private final Pose closeShootingFromPartnerPickupSegment3End = poseFactory.of(42.92, 14.34, 250);
    private final Pose closeShootingFromPartnerPickupSegment4Heading = poseFactory.of(42.92, 14.34, 250);

    public Path threeTipFlowerNearFromClose() {
        return Paths.curve(closeShootingFromPartnerPickup, threeTipNearControl1, threeTipNearControl2,
                threeTipNearFlower).heading(Interpolator.piecewise()
                .until(0.2095, Interpolator.linear(threeTipNearHeadingStart, threeTipNearFlower))
                .until(1, Interpolator.constant(threeTipNearFlower)));
    }

    public Path threeTipCloseShootingFromFlower() {
        return Paths.curve(threeTipNearFlower, closeShootingFromFlowerControl1, closeShootingFromPartnerPickup)
                .linear(threeTipNearFlower, closeShootingFromPartnerPickup);
    }

    public Path farPartnerPickup() {
        return Paths.curve(flowerFar, farPartnerPickupControl1, farPartnerPickupControl2, farPartnerPickup)
                .heading(Interpolator.piecewise()
                .until(0.1602, Interpolator.linear(farPartnerPickupSegment1Start, farPartnerPickupSegment1End))
                .until(0.3882, Interpolator.constant(farPartnerPickupSegment2Heading))
                .until(0.5836, Interpolator.linear(farPartnerPickupSegment3Start, farPartnerPickupSegment3End))
                .until(1, Interpolator.constant(farPartnerPickupSegment4Heading)));
    }

    public Path closeShootingFromPartnerPickup() {
        return Paths.curve(farPartnerPickup, closeShootingFromPartnerPickupControl1,
                closeShootingFromPartnerPickupControl2, closeShootingFromPartnerPickup)
                .heading(Interpolator.piecewise()
                .until(0.1901, Interpolator.constant(closeShootingFromPartnerPickupSegment1Heading))
                .until(0.5202, Interpolator.linear(closeShootingFromPartnerPickupSegment2Start, closeShootingFromPartnerPickupSegment2End))
                .until(0.7835, Interpolator.linear(closeShootingFromPartnerPickupSegment3Start, closeShootingFromPartnerPickupSegment3End))
                .until(1, Interpolator.constant(closeShootingFromPartnerPickupSegment4Heading)));
    }

    public Path threeTipParking() {
        return Paths.curve(closeShootingFromPartnerPickup, parkingControl1, parking)
                .linear(closeShootingFromPartnerPickup, parking);
    }

    // Reverse the existing far-to-near corridor to shoot the last flower balls at FAR.
    public Path farShootingFromNearFlower() {
        return Paths.curve(flowerNearFromFar, flowerNearFromFarControl2, flowerNearFromFarControl1, farShootingFromFlower).linear(flowerNearFromFar, farShootingFromFlower);
    }

    // Reuse the tested X=35 corridor to pass to the left of the hive after the CLOSE check.
    private final Pose closeToFarShootingControl1 = poseFactory.of(35, 20, 0);
    private final Pose closeToFarShootingControl2 = poseFactory.of(35, 85, 0);

    public Path closeToFarShooting() {
        return Paths.curve(closeShootingFromFlower, closeToFarShootingControl1,
                closeToFarShootingControl2, farShootingFromFlower)
                .linear(closeShootingFromFlower, farShootingFromFlower);
    }

    public Path parkingFromFar() {
        return Paths.line(farShootingFromFlower, parking).linear(farShootingFromFlower, parking);
    }
    // Six inches backward from the new garden pickup: intake faces -Y.
    private final Pose gardenBackup = poseFactory.of(7.5532, 13.3203, 270);

    public Path gardenBackup() {
        return line(gardenintakeFromClose, gardenBackup).constant(gardenintakeFromClose);
    }

    public Path gardenReturn() {
        return line(gardenBackup, gardenintakeFromClose).constant(gardenintakeFromClose);
    }

    private PathChain gardenPath, gardenBackupPath, gardenReturnPath, gardenToFarPath;
    private PathChain flowerFarPath, farReturnPath, flowerNearPath, closeReturnPath, parkingPath;
    private PathChain lastFarReturnPath, closeToFarPath, parkingFromFarPath;
    private PathChain threeTipFlowerNearPath, partnerPickupPath, partnerCloseReturnPath, threeTipParkingPath;
    private PathChain threeTipCloseReturnPath;
    private boolean threeTipAlone;
    private boolean previousThreeTipY;
    private long turretAimWaitStartedNanos;
    private boolean useLimelight = DEFAULT_USE_LIMELIGHT;
    // D-pad up/down selects this manually only while Limelight decisions are disabled.
    private boolean shootLastBallsFromFar = true;
    private final HiveUpWait2026 lastShotCloseHiveWait = new HiveUpWait2026();
    private int farBallsFed;

    private boolean autonStarted;
    private int loggedHiveStateChanges;
    private enum AutonStage {
        READY,
        SPIN_UP,
        SHOOT_PRELOADS,
        DRIVE_TO_GARDEN,
        DRIVE_TO_PARTNER,
        GARDEN_RETRY,
        DRIVE_TO_FLOWER,
        COLLECT,
        DRIVE_TO_SHOOT,
        CHECK_CLOSE_HIVE_UP,
        SHOOT,
        PARK,
        DONE
    }

    private AutonStage autonStage = AutonStage.READY;
    private long stageStartNanos;
    private final ShotSequenceController2026 shotSequence =
            new ShotSequenceController2026();
    private final AutonomousShooterRpm2026 shooterRpm = new AutonomousShooterRpm2026();
    private final AutonomousShooterStartup2026 startupReady = new AutonomousShooterStartup2026();
    private final RobotLogging2026 logging = new RobotLogging2026();
    private final AutonomousShotCoordinator2026 autonomousShots =
            new AutonomousShotCoordinator2026(shotSequence, shooterRpm, logging);

    public CloseShootingAloneWithTurret() {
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

    @Override
    public void onInit() {
        autonHandoff.reset();
        HiveUpWait2026.validateSettings(LAST_SHOT_CLOSE_HIVE_MAX_WAIT_SECONDS,
                LAST_SHOT_CLOSE_HIVE_UP_SETTLE_SECONDS);
        lastShotCloseHiveWait.reset();
        farBallsFed = 0;
        useLimelight = DEFAULT_USE_LIMELIGHT;
        shootLastBallsFromFar = true;
        threeTipAlone = previousThreeTipY = false;
        AutonomousShooterRpm2026.validateFixedTargets(SHOT_1_PRELOAD_RPM, SHOT_2_FAR_RPM, SHOT_3_FAR_RPM,
                SHOT_4_FAR_RPM, SHOT_4_CLOSE_RPM, THREE_TIP_SHOT_3_FAR_FLOWER_RPM, THREE_TIP_SHOT_5_CLOSE_RPM);
        validatePartnerPickupSettings();
        AutonomousShooterRpm2026.validateConfiguration(USE_SHOT_MAP);
        logging.registerConfigurationClass(ShotTable.class);
        HiveVisionSubsystem2026.INSTANCE.setRobotYSupplier(() -> PedroComponent.follower().getPose().getY());
        if (!TurretSubsystem2026.INSTANCE.usesTurretAim()) {
            throw new IllegalArgumentException("CloseShootingAloneWithTurret requires turret MODE=TRACKING");
        }
        if (!Double.isFinite(TURRET_AIM_MAX_WAIT_SECONDS) || TURRET_AIM_MAX_WAIT_SECONDS < 0) {
            throw new IllegalArgumentException("Turret aim wait must be finite and nonnegative");
        }
        logging.registerConfigurationClass(CloseShootingAloneWithTurret.class);
        AutonomousShooterStartup2026.validateConfiguration(SHOOTER_SPINUP_SECONDS);
        startupReady.reset();
        logging.registerConfigurationClass(AutonomousShooterStartup2026.class);
        shooterRpm.reset(SHOT_1_PRELOAD_RPM, USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
        TurretSubsystem2026.INSTANCE.prepareAutonomous();
        autonStarted = false;
        autonStage = AutonStage.READY;
        stageStartNanos = 0L;
        LEDControlSubsystem2026.INSTANCE.clearStagePulse();
        GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        // Clear any handoff left from an earlier run. This autonomous publishes
        // a fresh final pose only after Play has actually been pressed.
        GlobalRobotData.clearAutonomousReference();

        ShooterSubsystem2026.INSTANCE.stop();
        IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        FlowerIntakeSubsystem2026.INSTANCE.moveUp();
        shotSequence.reset();
        autonomousShots.prepareGateDuringInit();
        logging.registerConfigurationClass(AutonomousShotCoordinator2026.class);

        PedroComponent.follower().setStartingPose(start);
        buildPaths();
        logging.registerConfigurationClass(LEDControlSubsystem2026.class);
        LEDControlSubsystem2026.INSTANCE.beginAutonomousInit(GlobalRobotData.allianceSide);
    }

    private void buildPaths() {
        gardenPath = PedroComponent.follower().pathBuilder().addPath(gardenintakeFromClose())
                .addParametricCallback(GARDEN_SLOW_START, () ->
                        PedroComponent.follower().setMaxPowerScaling(GARDEN_SLOW_POWER)).build();
        gardenBackupPath = PedroComponent.follower().pathBuilder().addPath(gardenBackup()).build();
        gardenReturnPath = PedroComponent.follower().pathBuilder().addPath(gardenReturn()).build();
        gardenToFarPath = PedroComponent.follower().pathBuilder().addPath(gardenToFarShooting()).build();
        flowerFarPath = PedroComponent.follower().pathBuilder().addPath(flowerFar()).build();
        farReturnPath = PedroComponent.follower().pathBuilder().addPath(farShootingFromFlower()).build();
        flowerNearPath = PedroComponent.follower().pathBuilder().addPath(flowerNearFromFar()).build();
        closeReturnPath = PedroComponent.follower().pathBuilder().addPath(closeShootingFromFlower()).build();
        parkingPath = PedroComponent.follower().pathBuilder().addPath(parking()).build();
        lastFarReturnPath = PedroComponent.follower().pathBuilder().addPath(farShootingFromNearFlower()).build();
        closeToFarPath = PedroComponent.follower().pathBuilder().addPath(closeToFarShooting()).build();
        parkingFromFarPath = PedroComponent.follower().pathBuilder().addPath(parkingFromFar()).build();
        threeTipFlowerNearPath = PedroComponent.follower().pathBuilder().addPath(threeTipFlowerNearFromClose()).build();
        threeTipCloseReturnPath = PedroComponent.follower().pathBuilder().addPath(threeTipCloseShootingFromFlower()).build();
        partnerPickupPath = PedroComponent.follower().pathBuilder().addPath(farPartnerPickup())
                .addParametricCallback(PARTNER_PICKUP_SLOW_START, () ->
                        PedroComponent.follower().setMaxPowerScaling(PARTNER_PICKUP_SLOW_POWER)).build();
        partnerCloseReturnPath = PedroComponent.follower().pathBuilder().addPath(closeShootingFromPartnerPickup()).build();
        threeTipParkingPath = PedroComponent.follower().pathBuilder().addPath(threeTipParking()).build();
    }

    /**
     * Temporary Pedro 2 compatibility shim for pose declarations exported by
     * the Pedro 3 visualizer. When this project moves to Pedro 3, delete this
     * nested class and import com.pedropathing.api.PoseFactory instead.
     */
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

    private Command autonomousSequence() {
        return threeTipAlone ? threeTipAutonomousSequence() : standardAutonomousSequence();
    }

    private Command standardAutonomousSequence() {
        return new SequentialGroup(
                enterStage(AutonStage.SPIN_UP),
                new InstantCommand(() -> {
                    startupReady.start(System.nanoTime(), SHOOTER_SPINUP_SECONDS);
                    shooterRpm.start(SHOT_1_PRELOAD_RPM, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP,
                            PedroComponent.follower().getPose(), USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
                }),
                // Turret aiming runs in onUpdate while the stationary shooter spins up.
                waitForOpeningShooter(),
                enterStage(AutonStage.SHOOT_PRELOADS),
                shoot(0.5, shooterRpm::finishFirstVolley),

                collectFromGarden(),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_2_FAR_RPM)),
                new FollowPath(gardenToFarPath),
                enterStage(AutonStage.SHOOT),
                shoot(0.5, this::recordFarVolley),

                enterStage(AutonStage.DRIVE_TO_FLOWER),
                collectFlower(flowerFarPath, 2.5),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_3_FAR_RPM)),
                returnFromFlower(farReturnPath),
                //new Delay(0.75),
                enterStage(AutonStage.SHOOT),
                shoot(0.5, this::recordFarVolley),

                // Leave FAR immediately: flower pickup and travel provide time for the hive to tip.
                enterStage(AutonStage.DRIVE_TO_FLOWER),
                // TODO: Add a timeout for the near-flower approach from the far shooting spot.
                collectFlower(flowerNearPath, Double.POSITIVE_INFINITY),
                finalShotApproach(),
                enterStage(AutonStage.SHOOT),
                shoot(0.5),

                enterStage(AutonStage.PARK),
                new IfElseCommand(() -> shootLastBallsFromFar,
                        new FollowPath(parkingFromFarPath), new FollowPath(parkingPath)),
                new WaitUntil(() -> !shotSequence.isActive()),
                new InstantCommand(() -> ShooterSubsystem2026.INSTANCE.stop()),
                new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake()),
                enterStage(AutonStage.DONE)
        );
    }

    private Command threeTipAutonomousSequence() {
        return new SequentialGroup(
                enterStage(AutonStage.SPIN_UP),
                new InstantCommand(() -> {
                    startupReady.start(System.nanoTime(), SHOOTER_SPINUP_SECONDS);
                    shooterRpm.start(SHOT_1_PRELOAD_RPM, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP,
                            PedroComponent.follower().getPose(), USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
                }),
                waitForOpeningShooter(),
                enterStage(AutonStage.SHOOT_PRELOADS),
                shoot(0.5, shooterRpm::finishFirstVolley),
                collectFromGarden(),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_2_FAR_RPM)),
                new FollowPath(gardenToFarPath),
                enterStage(AutonStage.SHOOT), shoot(0.5, this::recordFarVolley),

                threeTipFarFlowerAndShoot(),
                threeTipCollectPartner(),
                threeTipPartnerShotApproach(),
                enterStage(AutonStage.SHOOT), shoot(0.5),
                // Evaluate AFTER the hive decision. FAR fallback always parks, as in standard mode.
                new IfElseCommand(() -> shootLastBallsFromFar,
                        new SequentialGroup(enterStage(AutonStage.PARK), new FollowPath(parkingFromFarPath)),
                        nearFlowerAndFinalCloseShot()),
                new WaitUntil(() -> !shotSequence.isActive()),
                new InstantCommand(() -> ShooterSubsystem2026.INSTANCE.stop()),
                new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake()),
                enterStage(AutonStage.DONE));
    }

    private Command threeTipFarFlowerAndShoot() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_FLOWER),
                new InstantCommand(() -> startShooter(THREE_TIP_SHOT_3_FAR_FLOWER_RPM)),
                // Match FarWithPartner's stationary Far-flower shot: delayed lowering, no retreat.
                collectUntilFull(new SequentialGroup(
                        new ParallelGroup(new FollowPath(flowerFarPath).endAfter(2.5),
                                new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                                new SequentialGroup(new Delay(0.2),
                                        new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveDown()))),
                        enterStage(AutonStage.COLLECT), new Delay(FLOWERY_WAIT_SECONDS))),
                enterStage(AutonStage.SHOOT), shoot(0.5, this::recordFarVolley));
    }

    private Command threeTipCollectNearFlower() {
        return collectUntilFull(new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_FLOWER),
                new ParallelGroup(
                        // TODO: Add a timeout for the Three Tip near-flower approach.
                        new FollowPath(threeTipFlowerNearPath),
                        new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                        new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveDown())),
                enterStage(AutonStage.COLLECT), new Delay(FLOWERY_WAIT_SECONDS)));
    }

    private Command threeTipCollectPartner() {
        return collectUntilFull(new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_PARTNER),
                new ParallelGroup(
                        new FollowPath(partnerPickupPath).endAfter(PARTNER_PICKUP_APPROACH_TIMEOUT_SECONDS),
                        new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                        new SequentialGroup(new Delay(0.5),
                                new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveUp()))),
                enterStage(AutonStage.COLLECT), new Delay(PARTNER_PICKUP_WAIT_SECONDS)));
    }

    private Command threeTipPartnerShotApproach() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                // Also raise on early-full departure if collection canceled the delayed raise.
                new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveUp()),
                new InstantCommand(() -> startShooter(SHOT_4_CLOSE_RPM)),
                followFromCurrent(partnerCloseReturnPath, this::partnerCloseReturnFromCurrent),
                new IfElseCommand(() -> useLimelight,
                        waitForCloseHiveUpOrTimeout(), new InstantCommand(() -> {})),
                new IfElseCommand(() -> shootLastBallsFromFar,
                        new SequentialGroup(
                                enterStage(AutonStage.DRIVE_TO_SHOOT),
                                new InstantCommand(() -> startShooter(SHOT_4_FAR_RPM)),
                                new FollowPath(closeToFarPath)),
                        new InstantCommand(() -> {})));
    }

    private Command nearFlowerAndFinalCloseShot() {
        return new SequentialGroup(
                threeTipCollectNearFlower(),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(THREE_TIP_SHOT_5_CLOSE_RPM)),
                returnFromFlower(threeTipCloseReturnPath),
                enterStage(AutonStage.SHOOT), shoot(0.5),
                enterStage(AutonStage.PARK), new FollowPath(threeTipParkingPath));
    }

    private PathChain partnerCloseReturnFromCurrent() {
        Pose current = PedroComponent.follower().getPose().copy();
        Path path = Paths.curve(current, closeShootingFromPartnerPickupControl1,
                closeShootingFromPartnerPickupControl2, closeShootingFromPartnerPickup)
                .heading(Interpolator.piecewise()
                        .until(0.1901, Interpolator.constant(current))
                        .until(0.5202, Interpolator.linear(current, closeShootingFromPartnerPickupSegment2End))
                        .until(0.7835, Interpolator.linear(closeShootingFromPartnerPickupSegment3Start, closeShootingFromPartnerPickupSegment3End))
                        .until(1, Interpolator.constant(closeShootingFromPartnerPickup)));
        return new PathChain(path);
    }

    /** Nominal geometry is exported; runtime starts at the actual early-full departure pose. */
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

    private static void validatePartnerPickupSettings() {
        if (!Double.isFinite(PARTNER_PICKUP_APPROACH_TIMEOUT_SECONDS) || PARTNER_PICKUP_APPROACH_TIMEOUT_SECONDS <= 0
                || !Double.isFinite(PARTNER_PICKUP_WAIT_SECONDS) || PARTNER_PICKUP_WAIT_SECONDS < 0
                || !Double.isFinite(PARTNER_PICKUP_SLOW_START) || PARTNER_PICKUP_SLOW_START < 0 || PARTNER_PICKUP_SLOW_START > 1
                || !Double.isFinite(PARTNER_PICKUP_SLOW_POWER) || PARTNER_PICKUP_SLOW_POWER <= 0 || PARTNER_PICKUP_SLOW_POWER > 1) {
            throw new IllegalArgumentException("Partner pickup requires a positive timeout, nonnegative wait, slowdown start 0..1 and power >0..1");
        }
    }

    /** Init-only mode selection; the later camera-controlled FAR/CLOSE branches remain runtime decisions. */
    private Command finalShotApproach() {
        return useLimelight ? visionLastShotApproach() : manualLastShotApproach();
    }

    private Command visionLastShotApproach() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_4_CLOSE_RPM)),
                closeFlowerReturnForMode(),
                waitForCloseHiveUpOrTimeout(),
                new IfElseCommand(() -> shootLastBallsFromFar,
                        new SequentialGroup(
                                enterStage(AutonStage.DRIVE_TO_SHOOT),
                                new InstantCommand(() -> startShooter(SHOT_4_FAR_RPM)),
                                new FollowPath(closeToFarPath)),
                        new InstantCommand(() -> {}))
        );
    }

    private Command manualLastShotApproach() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(shootLastBallsFromFar
                        ? SHOT_4_FAR_RPM : SHOT_4_CLOSE_RPM)),
                new IfElseCommand(() -> shootLastBallsFromFar,
                        farFlowerReturnForMode(), closeFlowerReturnForMode())
        );
    }

    private Command closeFlowerReturnForMode() {
        return returnFromFlower(closeReturnPath);
    }

    private Command farFlowerReturnForMode() {
        return returnFromFlower(lastFarReturnPath);
    }

    /** Positive current NEAR-face UP permits CLOSE; DOWN, missing tags or faults fall back FAR. */
    private Command waitForCloseHiveUpOrTimeout() {
        return new Command() {
            private boolean done;
            @Override public void start() {
                done = false;
                autonStage = AutonStage.CHECK_CLOSE_HIVE_UP;
                autonomousShots.setGatePreparationAllowed(true);
                stageStartNanos = System.nanoTime();
                LEDControlSubsystem2026.INSTANCE.signalStageChange();
                shootLastBallsFromFar = true;
                lastShotCloseHiveWait.startSnapshotCheckWithUpGrace(stageStartNanos,
                        LAST_SHOT_CLOSE_HIVE_MAX_WAIT_SECONDS, LAST_SHOT_CLOSE_HIVE_UP_SETTLE_SECONDS);
                logging.event("LAST_SHOT_CLOSE_HIVE_CHECK_START", lastShotCloseHiveWait.describe());
                update();
            }
            @Override public void update() {
                if (done) return;
                HiveVisionSubsystem2026 hive = HiveVisionSubsystem2026.INSTANCE;
                lastShotCloseHiveWait.update(System.nanoTime(), HiveUpWait2026.Observation.valueOf(
                        hive.getCurrentConfirmedState(Face.NEAR).name()), hive.getConfirmedUpSinceNanos(Face.NEAR));
                if (!lastShotCloseHiveWait.isFinished()) return;
                shootLastBallsFromFar = lastShotCloseHiveWait.getResult() != HiveUpWait2026.Result.VISION_UP_SETTLED;
                done = true;
                logging.event("LAST_SHOT_ROUTE", "source=LIMELIGHT face=NEAR shoot_last_from_far="
                        + shootLastBallsFromFar + " far_balls_fed=" + farBallsFed + " "
                        + lastShotCloseHiveWait.describe() + " " + hive.describe());
            }
            @Override public boolean isDone() { return done; }
            @Override public void stop(boolean interrupted) {
                done = true;
                if (interrupted && lastShotCloseHiveWait.isWaiting()) {
                    lastShotCloseHiveWait.cancel(System.nanoTime());
                    logging.event("LAST_SHOT_HIVE_CHECK_CANCELLED", lastShotCloseHiveWait.describe());
                }
            }
        }.named("Check CLOSE hive before final volley");
    }

    /** Count the load latched before feeding clears the count, not unverified scored balls. */
    private void recordFarVolley() {
        if (shotSequence.getFeedStartNanos() == 0L
                || !ShotSequenceController2026.isNormalCompletionReason(shotSequence.getEndReason())) return;
        int loaded = Math.max(0, Math.min(4, shotSequence.getStartBallCount()));
        farBallsFed += loaded;
        logging.event("FAR_VOLLEY_COUNT", "sequence=" + shotSequence.getSequenceCount()
                + " loaded_count=" + loaded + " far_balls_fed=" + farBallsFed + " expected_two_full_loads=8");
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

    private Command returnFromFlower(PathChain path) {
        return new ParallelGroup(new FollowPath(path), new SequentialGroup(new Delay(0.5),
                new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveUp())));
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

    /** Leave pickup immediately when full, including during a garden retry or post-path wait. */
    private Command collectUntilFull(Command collection) {
        return IntakeWithSensorsSubsystem2026.INSTANCE.collectUntilFull(collection, () -> {
            // A timed-out FollowPath may still be active while its subsequent Delay runs.
            PedroComponent.follower().breakFollowing();
            logging.event("COLLECTION_FULL_EXIT", "stage=" + autonStage + " balls=4");
        });
    }

    // Each sequence call supplies seconds from feed start before the next path can begin.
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
                    || stage == AutonStage.SHOOT);
            stageStartNanos = System.nanoTime();
            LEDControlSubsystem2026.INSTANCE.signalStageChange();
        });
    }

    private void addStageTelemetry() {
        telemetry.addData("Auton stage", "%d / %d: %s",
                autonStage.ordinal(), AutonStage.DONE.ordinal(), autonStage.name());
        double elapsedSeconds = stageStartNanos == 0L
                ? 0.0 : (System.nanoTime() - stageStartNanos) / 1e9;
        telemetry.addData("Time in stage", "%.2f sec", elapsedSeconds);
        telemetry.addData("Stage LED pulse", LEDControlSubsystem2026.INSTANCE.isStagePulseActive());
    }

    private void addHiveTelemetry() {
        HiveVisionSubsystem2026.INSTANCE.addTelemetry(telemetry);
    }

    private void logHiveStateChange() {
        HiveVisionSubsystem2026 hive = HiveVisionSubsystem2026.INSTANCE;
        if (hive.getStateChangeCount() == loggedHiveStateChanges) return;
        loggedHiveStateChanges = hive.getStateChangeCount();
        logging.event("HIVE_STATE", hive.describe());
    }

    private void updatePlanSelections(boolean left, boolean right, boolean up, boolean down) {
        if (left) {
            if (useLimelight) shootLastBallsFromFar = true;
            useLimelight = false;
        } else if (right) {
            useLimelight = true;
        }
        if (!useLimelight) {
            if (up) shootLastBallsFromFar = true;
            else if (down) shootLastBallsFromFar = false;
        }
    }

    private void updateThreeTipSelection(boolean y) {
        if (y && !previousThreeTipY) threeTipAlone = !threeTipAlone;
        previousThreeTipY = y;
    }


    @Override
    public void onWaitForStart() {
        autonomousShots.prepareGateDuringInit();
        Pose pose = PedroComponent.follower().getPose();

        updateThreeTipSelection(gamepad1.y);
        updatePlanSelections(gamepad1.dpad_left, gamepad1.dpad_right, gamepad1.dpad_up, gamepad1.dpad_down);
        if (gamepad1.x) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.BLUE;
        } else if (gamepad1.b) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;
        }
        // Rebuild in driver order, including when a previous loop left diagnostic items queued.
        LEDControlSubsystem2026.INSTANCE.updateAutonomousInit(GlobalRobotData.allianceSide,
                HiveVisionSubsystem2026.INSTANCE.isCameraCommunicating());
        telemetry.clearAll();
        telemetry.addData("Three Tip Alone (Y toggles)", threeTipAlone ? "ON" : "OFF — standard");
        telemetry.addLine("");
        telemetry.addData("<b>Alliance (X = BLUE, B = RED)</b>", GlobalRobotData.allianceSide);
        telemetry.addLine("");
        telemetry.addLine("<i>Hello Pickle of the robot</i>");
        telemetry.addLine("<i>This is an Mr. Todone Speaking,</i>");
        telemetry.addLine("----------------------------------------------");
        telemetry.addLine(GlobalRobotData.allianceSide == GlobalRobotData.COLOR.BLUE
                ? "<b><font color='blue'>Favorite fruit: Blueberries!!! (Blue)</font></b>"
                : "<b><font color='red'>Favorite fruit: Raspberries!!! (Red)</font></b>");
        telemetry.addLine("");
        telemetry.addData("Plan", threeTipAlone
                ? "close -> garden/far -> far flower/shot -> partner pickup/close -> near flower/close -> park (FAR fallback parks)"
                : "stationary close -> garden -> far -> far flower -> far -> close flower -> selected final shot -> park");
        telemetry.addLine("");

        telemetry.addData("Fixed RPMs: shots 1 / 2 / 3", "%.0f / %.0f / %.0f",
                SHOT_1_PRELOAD_RPM, SHOT_2_FAR_RPM, SHOT_3_FAR_RPM);
        telemetry.addData("Fixed RPMs: shot 4 FAR / CLOSE", "%.0f / %.0f",
                SHOT_4_FAR_RPM, SHOT_4_CLOSE_RPM);
        if (threeTipAlone) {
            telemetry.addData("Three Tip RPMs: Far flower / final CLOSE", "%.0f / %.0f",
                    THREE_TIP_SHOT_3_FAR_FLOWER_RPM, THREE_TIP_SHOT_5_CLOSE_RPM);
        }
        telemetry.addData("Minimum spin-up wait", "%.2f sec", SHOOTER_SPINUP_SECONDS);
        telemetry.addData(
                "Flower intake",
                FlowerIntakeSubsystem2026.INSTANCE.getPosition()
        );
        addStageTelemetry();
        TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);
        addHiveTelemetry();
        telemetry.addData(
                "Starting pose",
                "(%.2f, %.2f, %.1f deg)",
                pose.getX(),
                pose.getY(),
                Math.toDegrees(pose.getHeading())
        );
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        LEDControlSubsystem2026.INSTANCE.endAutonomousInit();
        logging.start(getClass().getSimpleName(), "AUTO", shotSequence, true);
        logging.event("AUTON_PLAN", "three_tip_alone=" + threeTipAlone + " limelight=" + useLimelight);
        autonStarted = true;
        loggedHiveStateChanges = -1;
        updateTurretAim(PedroComponent.follower().getPose());
        autonomousSequence().schedule();
    }

    @Override
    public void onUpdate() {
        telemetry.clearAll();
        TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);
        // The shared controller owns feed timing and the timed shooter boost.
        Pose pose = PedroComponent.follower().getPose();
        autonHandoff.capture(pose, IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount(),
                TurretSubsystem2026.INSTANCE.getLoggingController().snapshot());
        updateTurretAim(pose);
        shooterRpm.update(USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        ShooterSubsystem2026 shooter = ShooterSubsystem2026.INSTANCE;
        startupReady.update(System.nanoTime(), shooter.getControlSampleNanos(),
                shooter.getMeasuredFlywheelRpm(), shooter.getTargetFlywheelRpm(), shooter.isEnabled());
        autonomousShots.updateGatePreparation(
                PedroComponent.follower().getVelocity().getXComponent(),
                PedroComponent.follower().getVelocity().getYComponent(),
                Math.toDegrees(PedroComponent.follower().getPoseTracker().getAngularVelocity()));
        shotSequence.update();
        autonomousShots.update();
        telemetry.addData("Opening shooter readiness", startupReady.getResult());
        logging.update(pose, PedroComponent.follower(), autonStage.name(),
                "TURRET_GARDEN_FIRST;three_tip_alone=" + threeTipAlone + ";limelight=" + useLimelight + ";last_shot_far=" + shootLastBallsFromFar,
                shooterRpm.getMode(USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose));
        logHiveStateChange();
        logging.addTelemetry(telemetry);
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        addHiveTelemetry();

        addStageTelemetry();
        telemetry.addData("Follower busy", PedroComponent.follower().isBusy());
        telemetry.addData("X", "%.2f in", pose.getX());
        telemetry.addData("Y", "%.2f in", pose.getY());
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(pose.getHeading()));
        telemetry.addData("Shot sequence active", shotSequence.isActive());
        telemetry.addData(
                "Shot sequence time",
                "%.2f / %.2f sec",
                shotSequence.getElapsedSeconds(),
                shotSequence.getActiveFeedSeconds()
        );
        telemetry.addData("Shot boost active", shotSequence.isBoostActive());
        telemetry.addData(
                "Flower intake",
                FlowerIntakeSubsystem2026.INSTANCE.getPosition()
        );
        telemetry.addData(
                "Shooter motor RPM",
                "target %.0f / measured %.0f",
                ShooterSubsystem2026.INSTANCE.getTargetMotorRpm(),
                ShooterSubsystem2026.INSTANCE.getMeasuredMotorRpm()
        );
        telemetry.addData(
                "Shooter flywheel RPM",
                "target %.0f / measured %.0f",
                ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm(),
                ShooterSubsystem2026.INSTANCE.getMeasuredFlywheelRpm()
        );
        telemetry.update();
    }

    @Override
    public void onStop() {
        LEDControlSubsystem2026.INSTANCE.endAutonomousInit();
        HiveVisionSubsystem2026.INSTANCE.setClearHiveView(false);
        if (lastShotCloseHiveWait.isWaiting()) {
            lastShotCloseHiveWait.cancel(System.nanoTime());
            logging.event("LAST_SHOT_HIVE_CHECK_CANCELLED", lastShotCloseHiveWait.describe());
        }
        if (autonStarted) {
            autonHandoff.publish();
            logging.event("AUTON_HANDOFF", autonHandoff.describe());
        }
        logging.stop();
        autonomousShots.cancel();
        ShooterSubsystem2026.INSTANCE.stop();
        IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        LEDControlSubsystem2026.INSTANCE.clearStagePulse();


        TurretSubsystem2026.INSTANCE.stop();
        HiveVisionSubsystem2026.INSTANCE.stop();
        super.onStop();
    }
}

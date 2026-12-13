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
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.FollowPath;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Far-side partner strategies with a rear-zero tracking turret.
 * Owner: BioBuzz autonomous/pathing. File guide: doc/file-guides/FarWithPartnerWithTurret.md.
 *
 * <p>Init selection on gamepad 1:</p>
 * <ul>
 *     <li>Dpad down (default): stationary Start shot, far flower + shot, park.</li>
 *     <li>Dpad up: partner preloads only. Then collect CLOSE flower before garden;
 *     confirmed CLOSE UP permits shooting and garden pickup, otherwise shoot FAR and park.</li>
 *     <li>Dpad left/right: opening partner delay, measured from Play.</li>
 * </ul>
 */
@Configurable
@Autonomous(name = "Start Far With Partner With Turret", group = "Comp")
public class FarWithPartnerWithTurret extends NextFTCOpMode {
    private final AutonomousHandoff2026 autonHandoff = new AutonomousHandoff2026();

    // False preserves the tested fixed targets. True follows TeleOp's live regression/targets.
    public static boolean USE_DISTANCE_BASED_RPM = false;
    // Shared TeleOp RPM/feed map takes priority over regression; independent of ShotTable.ENABLED.
    public static boolean USE_SHOT_MAP = false;

    // Independent fixed RPMs for this opmode, numbered by volley (including preloads).
    // Used when map/regression is off, and as each volley's fixed fallback.
    public static double SHOT_1_PRELOAD_RPM = 2945.0;
    public static double SHOT_2_FAR_RPM = 2923.0;
    public static double SHOT_3_CLOSE_RPM = 2980.0;
    public static double SHOT_3_FAR_FALLBACK_RPM = 2945.0;
    public static double SHOT_4_CLOSE_RPM = 2980.0;
    public static boolean USE_FIRST_SHOT_LOW_RPM_OVERRIDE = true;
    // Optional minimum wait from shooter start, alongside RPM readiness.
    public static double SHOOTER_SPINUP_SECONDS = 0.0;
    public static double FLOWERY_WAIT_SECONDS = 1.0;
    // Close-flower heading reaches 180 degrees at t=0.4093. At t=0.42,
    // the updated curve has about 29.4 inches left before the pickup endpoint.
    public static double CLOSE_FLOWER_LOWER_PROGRESS = 0.42;
    // Maximum time for the full approach, including throughHive; collection wait follows.
    public static double GARDEN_APPROACH_TIMEOUT_SECONDS = 4.5;
    public static double GARDEN_SLOW_START = 0.75;
    public static double GARDEN_SLOW_POWER = 0.40;

    // One bounded nectar recovery, limited to this opmode's garden phase and departures.
    public static boolean ENABLE_GARDEN_RECOVERY = true;
    public static double GARDEN_STUCK_WINDOW_SECONDS = 0.75;
    public static double GARDEN_STUCK_DISTANCE_INCHES = 0.5;
    public static double GARDEN_STUCK_ANGLE_DEGREES = 5.0;
    public static double GARDEN_ARRIVAL_DISTANCE_INCHES = 3.0;
    public static double GARDEN_INTAKE_STALL_RATIO = 0.25;
    public static double GARDEN_INTAKE_STALL_SECONDS = 0.35;
    public static double GARDEN_INTAKE_STARTUP_SECONDS = 0.4;
    public static double GARDEN_RECOVERY_BACKUP_INCHES = 6.0;
    public static double GARDEN_RECOVERY_BACKUP_POWER = 0.35;
    public static double GARDEN_RECOVERY_BACKUP_SECONDS = 1.0;
    public static double GARDEN_RECOVERY_REVERSE_SECONDS = 0.5;
    public static double GARDEN_SHOOT_RETURN_TIMEOUT_SECONDS = 3.0;

    public static double GARDEN_INTAKE_WAIT_SECONDS = 1.0;
    public static double GARDEN_RETRY_WAIT_SECONDS = 0.5;
    public static double GARDEN_BACKUP_POWER = 0.5;
    public static double GARDEN_BACKUP_TIMEOUT_SECONDS = 1.0;
    public static double GARDEN_RETURN_TIMEOUT_SECONDS = 1.5;

    public static double DEFAULT_FIRST_SHOT_DELAY_SECONDS = 16.0;
    public static double FIRST_SHOT_DELAY_STEP_SECONDS = 1.0;
    public static double MAX_FIRST_SHOT_DELAY_SECONDS = 25.0;
    // Opening FAR-face wait at the stationary Start pose; timer fallback is measured from Play.
    public static boolean USE_HIVE_VISION_WAIT = true;
    public static double HIVE_UP_SETTLE_SECONDS = 0.10;
    public static double CLOSE_HIVE_MAX_WAIT_SECONDS = 4.0;
    public static double CLOSE_HIVE_UP_SETTLE_SECONDS = 0.10;

    // After the final garden pickup, the last close shot is only attempted if
    // fewer than this many seconds have passed since Start. Otherwise park.
    // Testing cutoff; the separate forced-parking deadline still takes priority.
    public static double LATEST_FINAL_CLOSE_SHOT_START_SECONDS = 23.0;

    public static double TURRET_AIM_MAX_WAIT_SECONDS = 0.75;
    public static double AUTON_DURATION_SECONDS = 30.0;
    public static double PARK_TIME_REMAINING_SECONDS = 3.0;
    // Time from the departure command, matching Close Alone's flower return timing.
    public static double FLOWER_RAISE_DELAY_SECONDS = 0.5;

    private static final int FULL_BALL_COUNT = 4;

    // -------------------------------------------------------------------------
    // PEDRO VISUALIZER POSES
    // -------------------------------------------------------------------------
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(62.5, 132, 90);
    private final Pose farShootingFromStart = poseFactory.of(35, 120, 117);
    private final Pose farShootingFromStartControl1 = poseFactory.of(61.42, 112, 0);
    private final Pose farShootingFromStartControl2 = poseFactory.of(45, 112, 0);
    private final Pose flowerfar = poseFactory.of(46.22, 128.8, 90);
    private final Pose flowerfarControl1 = poseFactory.of(53.1205, 113.1974, 0);
    private final Pose flowerfarSegment1Start = poseFactory.of(46.22, 128.8, 90);
    private final Pose flowerfarSegment1End = poseFactory.of(46.22, 128.8, 90);
    private final Pose flowerfarSegment2Start = poseFactory.of(46.22, 128.8, 90);
    private final Pose flowerfarSegment2End = poseFactory.of(46.22, 128.8, 90);
    private final Pose throughHive = poseFactory.of(55.9669, 45.3394, 90);
    private final Pose throughHiveControl1 = poseFactory.of(68.3998, 120.9034, 0);
    private final Pose throughHiveControl2 = poseFactory.of(58.2524, 48.7004, 0);
    private final Pose gardenFromHive = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenFromHiveControl1 = poseFactory.of(31.5941, 24.4275, 0);
    private final Pose gardenFromHiveControl2 = poseFactory.of(9.9048, 21.8446, 0);
    private final Pose gardenBackup = poseFactory.of(7.5532, 13.3203, 270);
    private final Pose gardenReturn = poseFactory.of(7.5, 6.33, 270);
    private final Pose closeShoot2Start = poseFactory.of(7.5, 6.33, 270);
    private final Pose closeShoot2 = poseFactory.of(42.924, 14.3419, 250);
    private final Pose closeShoot2Control1 = poseFactory.of(11.0166, 33.287, 0);
    private final Pose flowerNearFromClose = poseFactory.of(11, 49, 180);
    private final Pose closeFlowerFromHiveControl1 = poseFactory.of(43.0029, 33.8946, 0);
    private final Pose closeFlowerFromHiveControl2 = poseFactory.of(36.8512, 49.0427, 0);
    private final Pose closeFlowerFromHiveSegment1Start = poseFactory.of(11, 49, 90);
    private final Pose closeFlowerFromHiveSegment1End = poseFactory.of(11, 49, 180);
    private final Pose closeFlowerFromHiveSegment2Heading = poseFactory.of(11, 49, 180);
    private final Pose closeShoot3FromFlowerNearStart = poseFactory.of(11, 49, 180);
    private final Pose closeShoot3FromFlowerNear = poseFactory.of(42.924, 14.3419, 250);
    private final Pose closeShoot3FromFlowerNearControl1 = poseFactory.of(36.8512, 30, 0);
    // The partner parks in the rear of the box (around 13, 95), so parking from
    // the close side loops out around it and comes in from above.
    private final Pose farParkingFromClose = poseFactory.of(13, 119, 360);
    private final Pose farParkingFromCloseControl1 = poseFactory.of(16.5461, 62.3115, 0);
    private final Pose farParkingFromCloseControl2 = poseFactory.of(55.3972, 129.1871, 0);
    private final Pose farParkingFromFlowerNear = poseFactory.of(13, 119, 0);
    private final Pose farParkingFromFlowerNearControl1 = poseFactory.of(32, 55, 0);
    private final Pose farParkingFromFlowerNearControl2 = poseFactory.of(55.3972, 129.1871, 0);
    private final Pose farParkingFromFlowerNearSegment2Start = poseFactory.of(13, 119, 90);
    private final Pose farParkingFromFlowerNearSegment2End = poseFactory.of(13, 119, 0);
    private final Pose farParking = poseFactory.of(13, 119, 0);

    private final Pose throughHiveSegment1Heading = poseFactory.of(55.9669, 45.3394, 90);
    private final Pose farParkingFromCloseSegment1Start = poseFactory.of(13, 119, 250);
    private final Pose farParkingFromCloseSegment1End = poseFactory.of(13, 119, 0);

    public Path farShootingFromStart() {
        return Paths.curve(start, farShootingFromStartControl1, farShootingFromStartControl2, farShootingFromStart).linear(start, farShootingFromStart);
    }

    public Path flowerfar() {
        return Paths.curve(start, flowerfarControl1, flowerfar).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(flowerfarSegment1Start, flowerfarSegment1End)).until(1, Interpolator.linear(flowerfarSegment2Start, flowerfarSegment2End)));
    }

    public Path throughHive() {
        return Paths.curve(flowerfar, throughHiveControl1, throughHiveControl2, throughHive).heading(Interpolator.piecewise().until(1, Interpolator.constant(throughHiveSegment1Heading)));
    }

    public Path gardenFromHive() {
        return Paths.curve(throughHive, gardenFromHiveControl1, gardenFromHiveControl2, gardenFromHive).linear(throughHive, gardenFromHive);
    }

    public Path gardenBackup() {
        return Paths.line(gardenFromHive, gardenBackup).constant(gardenBackup);
    }

    public Path gardenReturn() {
        return Paths.line(gardenBackup, gardenReturn).constant(gardenReturn);
    }

    public Path closeShoot2() {
        return Paths.curve(closeShoot2Start, closeShoot2Control1, closeShoot2).linear(closeShoot2Start, closeShoot2);
    }

    public Path flowerNearFromClose() {
        return Paths.curve(closeShoot2, closeFlowerFromHiveControl1, closeFlowerFromHiveControl2, flowerNearFromClose).linear(closeShoot2, flowerNearFromClose);
    }

    public Path closeShoot3FromFlowerNear() {
        return Paths.curve(closeShoot3FromFlowerNearStart, closeShoot3FromFlowerNearControl1, closeShoot3FromFlowerNear).linear(closeShoot3FromFlowerNearStart, closeShoot3FromFlowerNear);
    }

    public Path farParkingFromClose() {
        return Paths.curve(closeShoot3FromFlowerNear, farParkingFromCloseControl1, farParkingFromCloseControl2, farParkingFromClose).heading(Interpolator.piecewise().until(1, Interpolator.linear(farParkingFromCloseSegment1Start, farParkingFromCloseSegment1End)));
    }

    public Path farParkingFromFlowerNear() {
        return Paths.curve(flowerNearFromClose, farParkingFromFlowerNearControl1, farParkingFromFlowerNearControl2, farParkingFromFlowerNear).heading(Interpolator.piecewise().until(0.5, Interpolator.tangent).until(1, Interpolator.linear(farParkingFromFlowerNearSegment2Start, farParkingFromFlowerNearSegment2End)));
    }

    // After the far flower, use the existing transit before approaching the CLOSE flower.
    public Path closeFlowerFromHive() {
        return Paths.curve(throughHive, closeFlowerFromHiveControl1, closeFlowerFromHiveControl2, flowerNearFromClose).heading(Interpolator.piecewise().until(0.4093, Interpolator.linear(closeFlowerFromHiveSegment1Start, closeFlowerFromHiveSegment1End)).until(1, Interpolator.constant(closeFlowerFromHiveSegment2Heading)));
    }

    // Close Alone's direct return shape/timing, with this opmode's updated pickup start.
    public Path closeShootingFromFlower() {
        return Paths.curve(closeShoot3FromFlowerNearStart, closeShoot3FromFlowerNearControl1, closeShoot3FromFlowerNear).linear(closeShoot3FromFlowerNearStart, closeShoot3FromFlowerNear);
    }

    public Path gardenFromCloseShooting() {
        return Paths.curve(closeShoot3FromFlowerNear, gardenFromHiveControl1,
                gardenFromHiveControl2, gardenFromHive).linear(closeShoot3FromFlowerNear, gardenFromHive);
    }

    private final Pose closeToFarShootingControl1 = poseFactory.of(35, 20, 0);
    private final Pose closeToFarShootingControl2 = poseFactory.of(35, 85, 0);

    public Path closeToFarShooting() {
        return Paths.curve(closeShoot3FromFlowerNear, closeToFarShootingControl1,
                closeToFarShootingControl2, farShootingFromStart).linear(closeShoot3FromFlowerNear, farShootingFromStart);
    }

    public Path farParkingAfterFallback() {
        return Paths.line(farShootingFromStart, farParking).linear(farShootingFromStart, farParking);
    }

    public Path farParkingAfterGarden() {
        return Paths.curve(gardenFromHive, farParkingFromCloseControl1,
                farParkingFromCloseControl2, farParkingFromClose).linear(gardenFromHive, farParkingFromClose);
    }

    public Path farParking() {
        return Paths.line(flowerfar, farParking).linear(flowerfar, farParking);
    }

    // -------------------------------------------------------------------------
    // PEDRO VISUALIZER PATH FIELDS
    // -------------------------------------------------------------------------
    private PathChain farShootingFromStartPath;
    private PathChain closeFlowerTransitPath, closeFlowerApproachPath, closeShotFromFlowerPath, gardenFromClosePath;
    private PathChain closeToFarPath, farParkingAfterFallbackPath;
    private PathChain farParkingAfterGardenPath;
    private PathChain flowerfarPath;
    private PathChain gardenThroughHivePath;
    private PathChain gardenBackupPath;
    private PathChain gardenReturnPath;
    private PathChain closeshoot2Path;
    private PathChain flowerNearFromClosePath;
    private PathChain closeShoot3FromFlowerNearPath;
    private PathChain farParkingPath;
    private PathChain farParkingFromClosePath;
    private PathChain farParkingFromFlowerNearPath;

    private boolean autonStarted;
    private int loggedHiveStateChanges;
    private boolean partnerOnlyShootsPreloads;
    private double firstShotDelaySeconds;
    private boolean previousDpadLeft;
    private boolean previousDpadRight;
    private long startPressedNanos;
    private long turretAimWaitStartedNanos;
    private Command runningAutonomous;

    private enum AutonStage {
        READY,
        SPIN_UP,
        WAIT_FOR_PARTNER,
        SHOOT_PRELOADS,
        CHECK_CLOSE_HIVE_UP,
        DRIVE_TO_FLOWER,
        COLLECT,
        DRIVE_TO_GARDEN,
        GARDEN_RETRY,
        DRIVE_TO_SHOOT,
        SHOOT,
        PARK,
        DONE
    }

    private AutonStage autonStage = AutonStage.READY;
    private long stageStartNanos;
    private boolean gardenProtectionActive, gardenRecoveryAttempted, gardenBackupSucceeded;
    private String gardenRecoveryStatus = "IDLE";
    private final ShotSequenceController2026 shotSequence =
            new ShotSequenceController2026();
    private final AutonomousShooterRpm2026 shooterRpm = new AutonomousShooterRpm2026();
    private final AutonomousShooterStartup2026 startupReady = new AutonomousShooterStartup2026();
    private final HiveUpWait2026 farHiveWait = new HiveUpWait2026();
    private final HiveUpWait2026 closeHiveWait = new HiveUpWait2026();
    private final RobotLogging2026 logging = new RobotLogging2026();
    private final AutonomousShotCoordinator2026 autonomousShots =
            new AutonomousShotCoordinator2026(shotSequence, shooterRpm, logging);

    public FarWithPartnerWithTurret() {
        addComponents(
                new PedroComponent(Constants::createFollower),
                new SubsystemComponent(
                        ShooterSubsystem2026.INSTANCE,
                        IntakeWithSensorsSubsystem2026.INSTANCE,
                        LEDControlSubsystem2026.INSTANCE,
                        FlowerIntakeSubsystem2026.INSTANCE,
                        TurretSubsystem2026.INSTANCE,
                        HiveVisionSubsystem2026.INSTANCE
                ),
                BulkReadComponent.INSTANCE
        );
    }

    @Override
    public void onInit() {
        autonHandoff.reset();
        if (!TurretSubsystem2026.INSTANCE.usesTurretAim()) {
            throw new IllegalArgumentException("FarWithPartnerWithTurret requires turret MODE=TRACKING");
        }
        validateTimingConfiguration();
        runningAutonomous = null;
        gardenProtectionActive = gardenRecoveryAttempted = gardenBackupSucceeded = false;
        gardenRecoveryStatus = "IDLE";
        AutonomousShooterRpm2026.validateFixedTargets(SHOT_1_PRELOAD_RPM, SHOT_2_FAR_RPM, SHOT_3_CLOSE_RPM, SHOT_3_FAR_FALLBACK_RPM, SHOT_4_CLOSE_RPM);
        AutonomousShooterRpm2026.validateConfiguration(USE_SHOT_MAP);
        logging.registerConfigurationClass(ShotTable.class);
        HiveVisionSubsystem2026.INSTANCE.setRobotYSupplier(() -> PedroComponent.follower().getPose().getY());
        AutonomousShooterStartup2026.validateConfiguration(SHOOTER_SPINUP_SECONDS);
        startupReady.reset();
        logging.registerConfigurationClass(AutonomousShooterStartup2026.class);
        shooterRpm.reset(SHOT_1_PRELOAD_RPM, USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
        TurretSubsystem2026.INSTANCE.prepareAutonomous();
        autonStarted = false;
        partnerOnlyShootsPreloads = false;
        firstShotDelaySeconds = DEFAULT_FIRST_SHOT_DELAY_SECONDS;
        HiveUpWait2026.validateSettings(firstShotDelaySeconds, HIVE_UP_SETTLE_SECONDS);
        farHiveWait.reset();
        closeHiveWait.reset();
        HiveUpWait2026.validateSettings(CLOSE_HIVE_MAX_WAIT_SECONDS, CLOSE_HIVE_UP_SETTLE_SECONDS);
        previousDpadLeft = false;
        previousDpadRight = false;
        startPressedNanos = 0L;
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
        closeFlowerTransitPath = PedroComponent.follower().pathBuilder().addPath(throughHive()).build();
        closeFlowerApproachPath = PedroComponent.follower().pathBuilder()
                .addPath(closeFlowerFromHive())
                .addParametricCallback(CLOSE_FLOWER_LOWER_PROGRESS, this::lowerFlowerForClosePickup)
                .build();
        closeShotFromFlowerPath = PedroComponent.follower().pathBuilder().addPath(closeShootingFromFlower()).build();
        gardenFromClosePath = PedroComponent.follower().pathBuilder().addPath(gardenFromCloseShooting()).build();
        closeToFarPath = PedroComponent.follower().pathBuilder().addPath(closeToFarShooting()).build();
        farParkingAfterFallbackPath = PedroComponent.follower().pathBuilder().addPath(farParkingAfterFallback()).build();
        farParkingAfterGardenPath = PedroComponent.follower().pathBuilder().addPath(farParkingAfterGarden()).build();
        farShootingFromStartPath = PedroComponent.follower().pathBuilder()
                .addPath(farShootingFromStart())
                .build();

        flowerfarPath = PedroComponent.follower().pathBuilder()
                .addPath(flowerfar())
                .build();

        gardenThroughHivePath = PedroComponent.follower().pathBuilder()
                .addPath(throughHive())
                .addPath(gardenFromHive())
                .addParametricCallback(GARDEN_SLOW_START, () ->
                        PedroComponent.follower().setMaxPowerScaling(GARDEN_SLOW_POWER))
                .build();

        gardenBackupPath = PedroComponent.follower().pathBuilder()
                .addPath(gardenBackup())
                .build();

        gardenReturnPath = PedroComponent.follower().pathBuilder()
                .addPath(gardenReturn())
                .build();

        closeshoot2Path = PedroComponent.follower().pathBuilder()
                .addPath(closeShoot2())
                .build();

        flowerNearFromClosePath = PedroComponent.follower().pathBuilder()
                .addPath(flowerNearFromClose())
                .build();

        closeShoot3FromFlowerNearPath = PedroComponent.follower().pathBuilder()
                .addPath(closeShoot3FromFlowerNear())
                .build();

        farParkingPath = PedroComponent.follower().pathBuilder()
                .addPath(farParking())
                .build();

        farParkingFromClosePath = PedroComponent.follower().pathBuilder()
                .addPath(farParkingFromClose())
                .build();

        farParkingFromFlowerNearPath = PedroComponent.follower().pathBuilder()
                .addPath(farParkingFromFlowerNear())
                .build();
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
        return new SequentialGroup(
                shootPreloadsAfterDelay(),
                farFlowerAndShoot(),
                partnerOnlyShootsPreloads
                        ? closeFlowerThenGarden()
                        : parkFrom(farParkingPath)
        );
    }

    private Command parkFrom(PathChain parkingPath) {
        return new SequentialGroup(
                enterStage(AutonStage.PARK),
                new ParallelGroup(
                        followFromCurrent(parkingPath, () -> new PathChain(normalParkingPathsFrom(
                                parkingPath, PedroComponent.follower().getPose(), flowerIsDown()))),
                        raiseFlowerAfterDelay()),
                new WaitUntil(() -> !shotSequence.isActive()),
                new InstantCommand(() -> ShooterSubsystem2026.INSTANCE.stop()),
                new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake()),
                enterStage(AutonStage.DONE)
        );
    }

    private Command shootPreloadsAfterDelay() {
        return new SequentialGroup(
                enterStage(AutonStage.SPIN_UP),
                new InstantCommand(() -> {
                    startupReady.start(System.nanoTime(), SHOOTER_SPINUP_SECONDS);
                    shooterRpm.start(SHOT_1_PRELOAD_RPM, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP,
                            PedroComponent.follower().getPose(), USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
                }),
                enterStage(AutonStage.WAIT_FOR_PARTNER),
                // FAR UP can release early; otherwise the selected Play-relative timer releases.
                waitForHiveUpOrPartnerTimeout(),
                waitForOpeningShooter(),
                enterStage(AutonStage.SHOOT_PRELOADS),
                shoot(0.75, () -> {
                    shooterRpm.finishFirstVolley();
                    startShooter(SHOT_2_FAR_RPM);
                })
        );
    }

    private Command farFlowerAndShoot() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_FLOWER),
                new InstantCommand(() -> startShooter(SHOT_2_FAR_RPM)),
                collectUntilFull(new SequentialGroup(
                    new ParallelGroup(
                            // Far-flower approach already has a 2.5-second timeout.
                            new FollowPath(flowerfarPath).endAfter(2.5),
                            new InstantCommand(() ->
                                    IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),

                            new SequentialGroup(
                                    new Delay(0.2),
                                    new InstantCommand(() ->
                                        FlowerIntakeSubsystem2026.INSTANCE.moveDown())
                            )
                    ),
                    enterStage(AutonStage.COLLECT),
                    new Delay(FLOWERY_WAIT_SECONDS)
                )),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                // Shoot at the pickup position; keep the flower mechanism down through this volley.
                //TODO Need to make sure we don't need to move to intake all pollen
                enterStage(AutonStage.SHOOT),
                shoot(0.75)
        );
    }

    private Command closeFlowerThenGarden() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_FLOWER),
                collectUntilFull(new SequentialGroup(
                        new ParallelGroup(
                                followFromCurrent(closeFlowerTransitPath, () -> new PathChain(
                                        closeFlowerTransitPathsFrom(PedroComponent.follower().getPose(), flowerIsDown()))),
                                new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                                raiseFlowerAfterDelay()),
                        // TODO: Add a timeout for the CLOSE-flower approach from FAR.
                        // Lower on this path's callback, after the planned 180-degree turn.
                        new FollowPath(closeFlowerApproachPath),
                        enterStage(AutonStage.COLLECT),
                        new Delay(FLOWERY_WAIT_SECONDS))),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_3_CLOSE_RPM)),
                new ParallelGroup(
                        followFromCurrent(closeShotFromFlowerPath, () -> new PathChain(
                                nearFlowerCloseShotPathsFrom(PedroComponent.follower().getPose(), flowerIsDown()))),
                        raiseFlowerAfterDelay()),
                waitForCloseHiveUpOrTimeout(),
                new IfElseCommand(this::closeHiveReady,
                        new SequentialGroup(enterStage(AutonStage.SHOOT), shoot(0.75), gardenAndFinalCloseShot()),
                        farFallbackShotAndPark())
        );
    }

    private Command gardenAndFinalCloseShot() {
        return guardGardenRecovery(new SequentialGroup(
                collectFromGarden(gardenFromClosePath),
                new IfElseCommand(this::hasTimeForFinalCloseShot,
                        new SequentialGroup(
                                enterStage(AutonStage.DRIVE_TO_SHOOT),
                                new InstantCommand(() -> startShooter(SHOT_4_CLOSE_RPM)),
                                new ParallelGroup(
                                        followFromCurrent(closeshoot2Path, () -> new PathChain(closeShotPathsFrom(
                                                PedroComponent.follower().getPose(), flowerIsDown()))),
                                        raiseFlowerAfterDelay()),
                                settleBeforeShot(0.25),
                                enterStage(AutonStage.SHOOT),
                                shoot(0.75),
                                parkFrom(farParkingFromClosePath)),
                        parkFrom(farParkingAfterGardenPath))
        ));
    }

    /** Wrap the garden, shot return and park so the first obstruction recovers and the next stops. */
    private Command guardGardenRecovery(Command routine) {
        return new Command() {
            private Command active;
            private GardenMotionWatch watch;
            private boolean done, recovering;
            @Override public void start() {
                done = recovering = false;
                gardenProtectionActive = ENABLE_GARDEN_RECOVERY;
                watch = new GardenMotionWatch();
                active = routine;
                active.start();
            }
            @Override public void update() {
                if (done) return;
                long now = System.nanoTime();
                String reason = "";
                if (gardenProtectionActive && !recovering) {
                    Pose pose = PedroComponent.follower().getPose();
                    Pose goal = autonStage == AutonStage.PARK ? farParking
                            : autonStage == AutonStage.DRIVE_TO_SHOOT ? closeShoot2 : gardenFromHive;
                    boolean travelling = PedroComponent.follower().isBusy()
                            && pose.distanceFrom(goal) > GARDEN_ARRIVAL_DISTANCE_INCHES;
                    // Give a full collection's cancellation callback priority over a stall observation.
                    boolean collectionFull = (autonStage == AutonStage.DRIVE_TO_GARDEN
                            || autonStage == AutonStage.COLLECT || autonStage == AutonStage.GARDEN_RETRY)
                            && IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount() >= FULL_BALL_COUNT;
                    if (collectionFull) travelling = false;
                    reason = watch.update(now, pose, travelling,
                            IntakeWithSensorsSubsystem2026.INSTANCE.getAppliedIntakeRpm(),
                            IntakeWithSensorsSubsystem2026.INSTANCE.getMeasuredIntakeMotorRpm());
                    double stageSeconds = (now-stageStartNanos)/1e9;
                    if (reason.isEmpty() && !collectionFull && autonStage == AutonStage.DRIVE_TO_GARDEN
                            && stageSeconds >= GARDEN_APPROACH_TIMEOUT_SECONDS)
                        reason = "GARDEN_APPROACH_TIMEOUT";
                    if (reason.isEmpty() && autonStage == AutonStage.DRIVE_TO_SHOOT
                            && stageSeconds >= GARDEN_SHOOT_RETURN_TIMEOUT_SECONDS)
                        reason = "SHOT_RETURN_TIMEOUT";
                    if (reason.isEmpty() && autonStage == AutonStage.PARK
                            && stageSeconds >= PARK_TIME_REMAINING_SECONDS)
                        reason = "PARK_TIMEOUT";
                }
                if (!reason.isEmpty()) {
                    logging.event("GARDEN_OBSTRUCTION", "reason=" + reason + " stage=" + autonStage
                            + " pose=" + PedroComponent.follower().getPose()
                            + " balls=" + IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount()
                            + " commanded_rpm=" + IntakeWithSensorsSubsystem2026.INSTANCE.getAppliedIntakeRpm()
                            + " measured_rpm=" + IntakeWithSensorsSubsystem2026.INSTANCE.getMeasuredIntakeMotorRpm());
                    active.stop(true);
                    stopGardenMotion();
                    if (gardenRecoveryAttempted || reason.equals("INVALID_POSE")) {
                        finishStopped("SECOND_OBSTRUCTION_" + reason);
                        return;
                    }
                    gardenRecoveryAttempted = true;
                    gardenRecoveryStatus = reason;
                    recovering = true;
                    active = recoverGardenAndFinish();
                    active.start();
                    return;
                }
                active.update();
                // Backup has its own finite timer; resume the watchdog for the escape route.
                if (recovering && !gardenRecoveryStatus.equals("BACKING_OUT")) {
                    recovering = false;
                    watch = new GardenMotionWatch();
                }
                if (active.isDone()) {
                    active.stop(false);
                    PedroComponent.follower().breakFollowing();
                    done = true;
                }
            }
            private void finishStopped(String reason) {
                gardenRecoveryStatus = reason;
                stopGardenMotion();
                ShooterSubsystem2026.INSTANCE.stop();
                autonStage = AutonStage.DONE;
                logging.event("GARDEN_RECOVERY_STOPPED", reason);
                done = true;
            }
            @Override public boolean isDone() { return done; }
            @Override public void stop(boolean interrupted) {
                if (done) return;
                done = true;
                active.stop(true);
                stopGardenMotion();
            }
        };
    }

    private void stopGardenMotion() {
        PedroComponent.follower().breakFollowing();
        autonomousShots.cancel();
        IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake();
        // Apply the closed gate and zero outputs immediately; preserve the tracked inventory.
        IntakeWithSensorsSubsystem2026.INSTANCE.periodic();
    }

    private Command recoverGardenAndFinish() {
        return new SequentialGroup(
                backOutOfGarden(),
                new IfElseCommand(() -> gardenBackupSucceeded,
                        new IfElseCommand(() -> hasTimeForFinalCloseShot()
                                && IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount() > 0,
                                new SequentialGroup(
                                        enterStage(AutonStage.DRIVE_TO_SHOOT),
                                        new InstantCommand(() -> startShooter(SHOT_4_CLOSE_RPM)),
                                        followFromCurrent(closeshoot2Path, () -> new PathChain(closeShotPathsFrom(
                                                PedroComponent.follower().getPose(), flowerIsDown()))),
                                        new IfElseCommand(() -> PedroComponent.follower().getPose()
                                                .distanceFrom(closeShoot2) <= GARDEN_ARRIVAL_DISTANCE_INCHES,
                                                new SequentialGroup(settleBeforeShot(0.25),
                                                        enterStage(AutonStage.SHOOT), shoot(0.75)),
                                                new InstantCommand(() -> logging.event("GARDEN_RECOVERY_SHOT_SKIPPED", "OUTSIDE_SHOOT_POSITION"))),
                                        parkFrom(farParkingFromClosePath)),
                                parkFrom(farParkingAfterGardenPath)),
                        new InstantCommand(() -> {
                            stopGardenMotion();
                            ShooterSubsystem2026.INSTANCE.stop();
                            autonStage = AutonStage.DONE;
                            gardenRecoveryStatus = "BACKUP_FAILED_STOPPED";
                            logging.event("GARDEN_RECOVERY_STOPPED", gardenRecoveryStatus);
                        })));
    }

    private Command backOutOfGarden() {
        return new Command() {
            private long started;
            private Pose origin;
            private Command backing;
            private boolean done, reverseStopped;
            @Override public void start() {
                done = reverseStopped = false;
                gardenBackupSucceeded = false;
                gardenRecoveryStatus = "BACKING_OUT";
                started = System.nanoTime();
                origin = PedroComponent.follower().getPose().copy();
                // Pedro heading zero points along the intake's forward direction.
                Pose destination = new Pose(
                        Math.max(6.5, Math.min(137.5, origin.getX()-GARDEN_RECOVERY_BACKUP_INCHES*Math.cos(origin.getHeading()))),
                        Math.max(6.5, Math.min(137.5, origin.getY()-GARDEN_RECOVERY_BACKUP_INCHES*Math.sin(origin.getHeading()))),
                        origin.getHeading());
                backing = new FollowPath(new PathChain(Paths.line(origin, destination).constant(origin)),
                        true, GARDEN_RECOVERY_BACKUP_POWER);
                backing.start();
                IntakeWithSensorsSubsystem2026.INSTANCE.runOnlyIntakeReverse();
                IntakeWithSensorsSubsystem2026.INSTANCE.periodic();
                logging.event("GARDEN_RECOVERY_BACKUP", "from=" + origin + " to=" + destination);
            }
            @Override public void update() {
                if (done) return;
                double elapsed = (System.nanoTime()-started)/1e9;
                backing.update();
                if (!reverseStopped && elapsed >= GARDEN_RECOVERY_REVERSE_SECONDS) {
                    IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake();
                    IntakeWithSensorsSubsystem2026.INSTANCE.periodic();
                    reverseStopped = true;
                }
                // Keep the full reverse pulse even if the backup arrives early.
                if (elapsed < GARDEN_RECOVERY_BACKUP_SECONDS
                        && !(backing.isDone() && reverseStopped)) return;
                gardenBackupSucceeded = PedroComponent.follower().getPose().distanceFrom(origin)
                        >= GARDEN_STUCK_DISTANCE_INCHES;
                done = true;
                backing.stop(true);
                stopGardenMotion();
                gardenRecoveryStatus = gardenBackupSucceeded ? "ESCAPING" : "BACKUP_FAILED";
                // The canceled approach's old timer cannot trip again while escape commands start.
                autonStage = AutonStage.COLLECT;
                stageStartNanos = System.nanoTime();
                logging.event("GARDEN_RECOVERY_BACKUP_END", gardenRecoveryStatus
                        + " distance_in=" + PedroComponent.follower().getPose().distanceFrom(origin));
            }
            @Override public boolean isDone() { return done; }
            @Override public void stop(boolean interrupted) {
                if (!done) backing.stop(true);
                done = true;
                stopGardenMotion();
            }
        };
    }

    /** Position/angle window and sustained low RPM, sampled only inside the garden guard. */
    static final class GardenMotionWatch {
        private Pose anchor;
        private long motionSince, intakeSince, stalledSince;
        String update(long now, Pose pose, boolean travelling, double commandedRpm, double measuredRpm) {
            if (!Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
                    || !Double.isFinite(pose.getHeading())) return "INVALID_POSE";
            double angle = anchor == null ? 0 : Math.abs(Math.toDegrees(Math.atan2(
                    Math.sin(pose.getHeading()-anchor.getHeading()), Math.cos(pose.getHeading()-anchor.getHeading()))));
            if (!travelling || anchor == null || pose.distanceFrom(anchor) >= GARDEN_STUCK_DISTANCE_INCHES
                    || angle >= GARDEN_STUCK_ANGLE_DEGREES) {
                anchor = pose.copy();
                motionSince = now;
            } else if ((now-motionSince)/1e9 >= GARDEN_STUCK_WINDOW_SECONDS) return "CHASSIS_STUCK";
            if (commandedRpm <= 0 || !Double.isFinite(commandedRpm)) {
                intakeSince = stalledSince = 0;
            } else {
                if (intakeSince == 0) intakeSince = now;
                boolean slow = !Double.isFinite(measuredRpm)
                        || Math.abs(measuredRpm) < commandedRpm*GARDEN_INTAKE_STALL_RATIO;
                if (!slow || (now-intakeSince)/1e9 < GARDEN_INTAKE_STARTUP_SECONDS) stalledSince = 0;
                else {
                    if (stalledSince == 0) stalledSince = now;
                    if ((now-stalledSince)/1e9 >= GARDEN_INTAKE_STALL_SECONDS) return "INTAKE_STALL";
                }
            }
            return "";
        }
    }

    private boolean closeHiveReady() {
        return closeHiveWait.getResult() == HiveUpWait2026.Result.VISION_UP_SETTLED;
    }

    private Command farFallbackShotAndPark() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_3_FAR_FALLBACK_RPM)),
                followFromCurrent(closeToFarPath, () -> new PathChain(
                        closeToFarPathsFrom(PedroComponent.follower().getPose(), flowerIsDown()))),
                enterStage(AutonStage.SHOOT), autonomousShots.farHelpShot(shoot(0.75), this::secondsSinceStart),
                parkFrom(farParkingAfterFallbackPath)
        );
    }

    private Command waitForCloseHiveUpOrTimeout() {
        return new Command() {
            private boolean done;
            @Override public void start() {
                done = false;
                autonStage = AutonStage.CHECK_CLOSE_HIVE_UP;
                autonomousShots.setGatePreparationAllowed(true);
                stageStartNanos = System.nanoTime();
                LEDControlSubsystem2026.INSTANCE.signalStageChange();
                closeHiveWait.startSnapshotCheckWithUpGrace(stageStartNanos, CLOSE_HIVE_MAX_WAIT_SECONDS, CLOSE_HIVE_UP_SETTLE_SECONDS);
                logging.event("CLOSE_FLOWER_HIVE_CHECK_START", closeHiveWait.describe());
                update();
            }
            @Override public void update() {
                if (done) return;
                HiveVisionSubsystem2026 hive = HiveVisionSubsystem2026.INSTANCE;
                closeHiveWait.update(System.nanoTime(), HiveUpWait2026.Observation.valueOf(
                        hive.getCurrentConfirmedState(Face.NEAR).name()), hive.getConfirmedUpSinceNanos(Face.NEAR));
                if (!closeHiveWait.isFinished()) return;
                done = true;
                logging.event("CLOSE_FLOWER_SHOT_ROUTE", "shoot_close=" + closeHiveReady()
                        + " skip_garden=" + !closeHiveReady() + " " + closeHiveWait.describe() + " " + hive.describe());
            }
            @Override public boolean isDone() { return done; }
            @Override public void stop(boolean interrupted) {
                done = true;
                if (interrupted && closeHiveWait.isWaiting()) {
                    closeHiveWait.cancel(System.nanoTime());
                    logging.event("CLOSE_FLOWER_HIVE_CHECK_CANCELLED", closeHiveWait.describe());
                }
            }
        }.named("Check CLOSE hive after close flower");
    }

    private boolean hasTimeForFinalCloseShot() {
        return secondsSinceStart() < LATEST_FINAL_CLOSE_SHOT_START_SECONDS;
    }

    /**
     * Drives into the garden corner while intaking. If the robot is not full
     * after the wait, it backs up and drives back in once more.
     */
    private Command collectFromGarden(PathChain approachPath) {
        return collectUntilFull(new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_GARDEN),
                new ParallelGroup(
                        // Keep trying during the collection wait if the corner is blocked.
                        followFromCurrent(approachPath, this::gardenApproachFromCurrent)
                                .endAfter(GARDEN_APPROACH_TIMEOUT_SECONDS),
                        new InstantCommand(() ->
                                IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                        raiseFlowerAfterDelay()
                ),
                enterStage(AutonStage.COLLECT),
                new Delay(GARDEN_INTAKE_WAIT_SECONDS),
                new IfElseCommand(
                        () -> IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount()
                                < FULL_BALL_COUNT,
                        new SequentialGroup(
                                enterStage(AutonStage.GARDEN_RETRY),
                                // Short moves into the wall may never reach the
                                // path end, so each one is time limited.
                                new FollowPath(gardenBackupPath, true, GARDEN_BACKUP_POWER)
                                        .endAfter(GARDEN_BACKUP_TIMEOUT_SECONDS),
                                new FollowPath(gardenReturnPath, true, GARDEN_SLOW_POWER)
                                        .endAfter(GARDEN_RETURN_TIMEOUT_SECONDS),
                                new Delay(GARDEN_RETRY_WAIT_SECONDS)
                        )
                )
        ));
    }

    /** Leave pickup immediately when full, including during a garden retry or post-path wait. */
    private Command collectUntilFull(Command collection) {
        return IntakeWithSensorsSubsystem2026.INSTANCE.collectUntilFull(collection, () -> {
            // A timed-out FollowPath may still be active while its subsequent Delay runs.
            PedroComponent.follower().breakFollowing();
            logging.event("COLLECTION_FULL_EXIT", "stage=" + autonStage + " balls=4");
        });
    }

    // Gate preparation runs alongside the existing post-arrival pause.
    private Command settleBeforeShot(double seconds) {
        return new ParallelGroup(
                new InstantCommand(() -> autonomousShots.setGatePreparationAllowed(true)),
                new Delay(seconds));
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

    /** Optional opening FAR-face wait; its fallback deadline is measured from Play. */
    private Command waitForHiveUpOrPartnerTimeout() {
        return HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeoutWithUpGrace(
                "FAR_PARTNER_TIP_2", farHiveWait, Face.FAR,
                () -> startPressedNanos, () -> firstShotDelaySeconds,
                () -> HIVE_UP_SETTLE_SECONDS, () -> USE_HIVE_VISION_WAIT,
                logging::event);
    }

    private double secondsSinceStart() {
        return startPressedNanos == 0L
                ? 0.0 : (System.nanoTime() - startPressedNanos) / 1e9;
    }

    private void startShooter(double fixedRpm) {
        shooterRpm.start(fixedRpm, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, PedroComponent.follower().getPose());
    }

    private static void validateTimingConfiguration() {
        double[] recoveryPositive = {GARDEN_STUCK_WINDOW_SECONDS, GARDEN_STUCK_DISTANCE_INCHES,
                GARDEN_STUCK_ANGLE_DEGREES, GARDEN_ARRIVAL_DISTANCE_INCHES, GARDEN_INTAKE_STALL_RATIO,
                GARDEN_INTAKE_STALL_SECONDS, GARDEN_INTAKE_STARTUP_SECONDS, GARDEN_RECOVERY_BACKUP_INCHES,
                GARDEN_RECOVERY_BACKUP_POWER, GARDEN_RECOVERY_BACKUP_SECONDS, GARDEN_RECOVERY_REVERSE_SECONDS,
                GARDEN_SHOOT_RETURN_TIMEOUT_SECONDS};
        for (double value : recoveryPositive)
            if (!Double.isFinite(value) || value <= 0)
                throw new IllegalArgumentException("Garden recovery settings must be finite and positive");
        if (GARDEN_INTAKE_STALL_RATIO > 1 || GARDEN_RECOVERY_BACKUP_POWER > 1
                || GARDEN_RECOVERY_REVERSE_SECONDS > GARDEN_RECOVERY_BACKUP_SECONDS)
            throw new IllegalArgumentException("Garden recovery ratio/power must be <=1 and reverse must fit backup time");

        if (!Double.isFinite(AUTON_DURATION_SECONDS) || AUTON_DURATION_SECONDS <= 0
                || !Double.isFinite(PARK_TIME_REMAINING_SECONDS) || PARK_TIME_REMAINING_SECONDS <= 0
                || PARK_TIME_REMAINING_SECONDS >= AUTON_DURATION_SECONDS
                || !Double.isFinite(TURRET_AIM_MAX_WAIT_SECONDS) || TURRET_AIM_MAX_WAIT_SECONDS < 0
                || !Double.isFinite(FLOWER_RAISE_DELAY_SECONDS) || FLOWER_RAISE_DELAY_SECONDS < 0) {
            throw new IllegalArgumentException("Invalid far-turret timing or flower raise delay settings");
        }
        if (!Double.isFinite(CLOSE_FLOWER_LOWER_PROGRESS)
                || CLOSE_FLOWER_LOWER_PROGRESS < 0.4093 || CLOSE_FLOWER_LOWER_PROGRESS > 1) {
            throw new IllegalArgumentException("CLOSE_FLOWER_LOWER_PROGRESS must be between 0.4093 and 1.0, after the planned turn");
        }
    }

    static boolean shouldStartDeadlinePark(double elapsedSeconds, boolean alreadyParkingOrDone) {
        return !alreadyParkingOrDone
                && elapsedSeconds >= AUTON_DURATION_SECONDS - PARK_TIME_REMAINING_SECONDS;
    }

    private boolean flowerIsDown() {
        return FlowerIntakeSubsystem2026.INSTANCE.getPosition() == FlowerIntakeSubsystem2026.Position.DOWN;
    }

    private void lowerFlowerForClosePickup() {
        FlowerIntakeSubsystem2026.INSTANCE.moveDown();
        Pose pose = PedroComponent.follower().getPose();
        logging.event("CLOSE_FLOWER_LOWERED", "path_t=" + PedroComponent.follower().getCurrentTValue()
                + " distance_to_pickup_in=" + pose.distanceFrom(flowerNearFromClose)
                + " heading_deg=" + Math.toDegrees(pose.getHeading()));
    }

    /** Runs beside the departure path, exactly like Close Alone's delayed flower raise. */
    private Command raiseFlowerAfterDelay() {
        return new SequentialGroup(
                new Delay(FLOWER_RAISE_DELAY_SECONDS),
                new InstantCommand(() -> {
                    FlowerIntakeSubsystem2026.INSTANCE.moveUp();
                    logging.event("FLOWER_RAISED_AFTER_DELAY", "delay_s=" + FLOWER_RAISE_DELAY_SECONDS);
                }));
    }

    private static Pose copyPose(Pose pose) {
        return new Pose(pose.getX(), pose.getY(), pose.getHeading());
    }

    /** Use the visualizer's heading schedule on the actual-pose transit too. */
    public Path[] gardenApproachPathsFrom(Pose pose, boolean flowerDown) {
        List<Path> paths = new ArrayList<>();
        Pose current = copyPose(pose);
        if (current.getY() <= 72) {
            paths.add(Paths.curve(current, gardenFromHiveControl1, gardenFromHiveControl2, gardenFromHive)
                    .linear(current, gardenFromHive));
            return paths.toArray(new Path[0]);
        }
        Path transit = Paths.curve(current, throughHiveControl1, throughHiveControl2, throughHive);
        transit.setHeadingInterpolation(throughHive().getHeadingInterpolator());
        paths.add(transit);
        paths.add(gardenFromHive());
        return paths.toArray(new Path[0]);
    }

    private PathChain gardenApproachFromCurrent() {
        com.pedropathing.paths.PathBuilder builder = PedroComponent.follower().pathBuilder();
        for (Path path : gardenApproachPathsFrom(PedroComponent.follower().getPose(), flowerIsDown()))
            builder.addPath(path);
        return builder.addParametricCallback(GARDEN_SLOW_START, () ->
                PedroComponent.follower().setMaxPowerScaling(GARDEN_SLOW_POWER)).build();
    }

    public Path[] closeFlowerTransitPathsFrom(Pose pose, boolean flowerDown) {
        List<Path> paths = new ArrayList<>();
        Pose current = copyPose(pose);
        Path transit = Paths.curve(current, throughHiveControl1, throughHiveControl2, throughHive);
        transit.setHeadingInterpolation(throughHive().getHeadingInterpolator());
        paths.add(transit);
        return paths.toArray(new Path[0]);
    }

    public Path[] nearFlowerCloseShotPathsFrom(Pose pose, boolean flowerDown) {
        // If collection filled during the FAR transit, still use its safe corridor to CLOSE.
        if (pose.getY() > 72) return closeShotPathsFrom(pose, flowerDown);
        // Keep the tuned nominal return curve with this opmode's updated pickup start,
        // including when contact/full count ends collection before the nominal endpoint.
        return new Path[]{closeShootingFromFlower()};
    }

    public Path[] closeToFarPathsFrom(Pose pose, boolean flowerDown) {
        List<Path> paths = new ArrayList<>();
        Pose current = copyPose(pose);
        paths.add(Paths.curve(current, closeToFarShootingControl1, closeToFarShootingControl2,
                farShootingFromStart).linear(current, farShootingFromStart));
        return paths.toArray(new Path[0]);
    }

    /** Preserve each normal parking curve, reanchoring only its departure to the current pose. */
    public Path[] normalParkingPathsFrom(PathChain nominal, Pose pose, boolean flowerDown) {
        List<Path> paths = new ArrayList<>();
        Pose current = copyPose(pose);
        for (int i = 0; i < nominal.size(); i++) {
            Path original = nominal.getPath(i);
            List<Pose> controls = new ArrayList<>(original.getControlPoints());
            controls.set(0, current);
            Path path = controls.size() == 2
                    ? Paths.line(controls.get(0), controls.get(1))
                    : Paths.curve(controls.toArray(new Pose[0]));
            path.setHeadingInterpolation(original.getHeadingInterpolator());
            paths.add(path);
            current = original.endPose();
        }
        return paths.toArray(new Path[0]);
    }

    /** Actual-pose departure after four balls: never return to the garden endpoint first. */
    public Path[] closeShotPathsFrom(Pose pose, boolean flowerDown) {
        List<Path> paths = new ArrayList<>();
        Pose current = copyPose(pose);
        if (current.getY() > throughHive.getY()) {
            Pose corridorControl1 = new Pose(throughHiveControl1.getX(), current.getY());
            Pose corridorControl2 = new Pose(throughHiveControl2.getX(),
                    Math.min(current.getY(), throughHiveControl2.getY()));
            paths.add(Paths.curve(current, corridorControl1, corridorControl2, throughHive)
                    .linear(current, throughHive));
            current = throughHive;
        }
        if (current.getX() < 20 && current.getY() < 25) {
            paths.add(Paths.curve(current, closeShoot2Control1, closeShoot2).linear(current, closeShoot2));
        } else {
            paths.add(Paths.line(current, closeShoot2).linear(current, closeShoot2));
        }
        return paths.toArray(new Path[0]);
    }

    /** Escape from the actual location; cross to the parking box above the hive. */
    public Path[] parkingPathsFrom(Pose pose, boolean flowerDown) {
        List<Path> paths = new ArrayList<>();
        Pose current = copyPose(pose);
        if (current.getY() < 110) {
            // Stay on the corridor already in use instead of cutting across the hive.
            double corridorX = current.getX() > 45 && current.getY() > 35 ? 68.3998 : 32.0;
            Pose aboveHive = new Pose(corridorX, 110, current.getHeading());
            paths.add(Paths.line(current, aboveHive).constant(current));
            current = aboveHive;
        }
        paths.add(Paths.line(current, farParking).linear(current, farParking));
        return paths.toArray(new Path[0]);
    }

    /** The nominal chain is for visualizer export; runtime geometry starts at the actual pose. */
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

    private void abortForParking() {
        logging.event("AUTON_PARK_DEADLINE", "elapsed_s=" + secondsSinceStart() + " stage=" + autonStage
                + " balls=" + IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount());
        PedroComponent.follower().breakFollowing();
        autonomousShots.cancel(); // Close gate, clear boost and suppress after-feed callbacks.
        ShooterSubsystem2026.INSTANCE.stop();
        IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
    }

    private Command deadlinePark() {
        Command parking = new SequentialGroup(
                enterStage(AutonStage.PARK),
                new ParallelGroup(
                        followFromCurrent(farParkingPath, () -> new PathChain(parkingPathsFrom(
                                PedroComponent.follower().getPose(), flowerIsDown()))),
                        raiseFlowerAfterDelay()),
                enterStage(AutonStage.DONE));
        return gardenProtectionActive ? guardGardenRecovery(parking) : parking;
    }

    /** Tests use fake children/clock; the production predicate watches every autonomous stage. */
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


    private Command enterStage(AutonStage stage) {
        return new InstantCommand(() -> {
            // This indicates command progression, not verified physical arrival.
            autonStage = stage;
            autonomousShots.setGatePreparationAllowed(stage == AutonStage.READY
                    || stage == AutonStage.SPIN_UP
                    || stage == AutonStage.SHOOT_PRELOADS
                    || stage == AutonStage.SHOOT
                    || stage == AutonStage.WAIT_FOR_PARTNER);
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


    private void logHiveStateChange() {
        HiveVisionSubsystem2026 hive = HiveVisionSubsystem2026.INSTANCE;
        if (hive.getStateChangeCount() == loggedHiveStateChanges) return;
        loggedHiveStateChanges = hive.getStateChangeCount();
        logging.event("HIVE_STATE", hive.describe());
    }

    @Override
    public void onWaitForStart() {
        autonomousShots.prepareGateDuringInit();
        if (gamepad1.x) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.BLUE;
        } else if (gamepad1.b) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;
        }

        if (gamepad1.dpad_up) {
            partnerOnlyShootsPreloads = true;
        } else if (gamepad1.dpad_down) {
            partnerOnlyShootsPreloads = false;
        }

        boolean dpadLeft = gamepad1.dpad_left;
        boolean dpadRight = gamepad1.dpad_right;
        if (dpadLeft && !previousDpadLeft) {
            firstShotDelaySeconds = Math.max(
                    0.0, firstShotDelaySeconds - FIRST_SHOT_DELAY_STEP_SECONDS);
        }
        if (dpadRight && !previousDpadRight) {
            firstShotDelaySeconds = Math.min(
                    MAX_FIRST_SHOT_DELAY_SECONDS,
                    firstShotDelaySeconds + FIRST_SHOT_DELAY_STEP_SECONDS);
        }
        previousDpadLeft = dpadLeft;
        previousDpadRight = dpadRight;

        LEDControlSubsystem2026.INSTANCE.updateAutonomousInit(GlobalRobotData.allianceSide,
                HiveVisionSubsystem2026.INSTANCE.isCameraCommunicating());
        telemetry.clearAll();
        telemetry.addData("Partner (dpad UP / DOWN)", partnerOnlyShootsPreloads
                ? "PRELOADS ONLY (UP)" : "SHOOTS TWICE (DOWN)");
        telemetry.addData("First shot delay (dpad L/R)", "%.0f sec after Start", firstShotDelaySeconds);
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
        telemetry.addData(
                "Plan",
                partnerOnlyShootsPreloads
                        ? "PARTNER PRELOADS ONLY (dpad up): start shot -> far flower + shot -> close flower -> CLOSE check -> garden + CLOSE or FAR fallback -> park"
                        : "DEFAULT (dpad down): start shot -> far flower + shot -> park"
        );
        telemetry.addLine("");

        HiveVisionSubsystem2026.INSTANCE.addTelemetry(telemetry);
        TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);
        Pose pose = PedroComponent.follower().getPose();
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        addStageTelemetry();
        if (closeHiveWait.getResult() != HiveUpWait2026.Result.IDLE)
            telemetry.addData("CLOSE flower hive check", closeHiveWait.describe());
        telemetry.addData("Minimum spin-up wait", "%.2f sec", SHOOTER_SPINUP_SECONDS);
        telemetry.addData("Fixed RPMs: shots 1 / 2 / 3 / 4", "%.0f / %.0f / %.0f / %.0f",
                SHOT_1_PRELOAD_RPM, SHOT_2_FAR_RPM, SHOT_3_CLOSE_RPM, SHOT_4_CLOSE_RPM);
        telemetry.addData("Fixed RPM: shot 3 FAR fallback", "%.0f", SHOT_3_FAR_FALLBACK_RPM);
        telemetry.addData(
                "Flower intake",
                FlowerIntakeSubsystem2026.INSTANCE.getPosition()
        );
        telemetry.addData(
                "Starting pose",
                "(%.2f, %.2f, %.1f deg)",
                pose.getX(),
                pose.getY(),
                Math.toDegrees(pose.getHeading())
        );
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        LEDControlSubsystem2026.INSTANCE.endAutonomousInit();
        logging.start(getClass().getSimpleName(), "AUTO", shotSequence, true);
        autonStarted = true;
        loggedHiveStateChanges = -1;
        startPressedNanos = System.nanoTime();
        runningAutonomous = new ParkDeadlineCommand(
                new SequentialGroup(new WaitUntil(TurretSubsystem2026.INSTANCE::canShoot), autonomousSequence()),
                this::deadlinePark,
                () -> shouldStartDeadlinePark(secondsSinceStart(), autonStage == AutonStage.PARK
                        || autonStage == AutonStage.DONE),
                this::abortForParking);
        runningAutonomous.schedule();
    }

    @Override
    public void onUpdate() {
        telemetry.clearAll();
        TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);
        // The shared controller owns feed timing and the timed shooter boost.
        Pose pose = PedroComponent.follower().getPose();
        updateTurretAim(pose);
        autonHandoff.capture(pose, IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount(),
                TurretSubsystem2026.INSTANCE.getLoggingController().snapshot());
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
                (partnerOnlyShootsPreloads ? "EXTENDED" : "TWO_FAR_SHOTS_PARK")
                        + ";first_delay_s=" + firstShotDelaySeconds,
                shooterRpm.getMode(USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose));
        logHiveStateChange();
        logging.addTelemetry(telemetry);
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        HiveVisionSubsystem2026.INSTANCE.addTelemetry(telemetry);

        addStageTelemetry();
        if (closeHiveWait.getResult() != HiveUpWait2026.Result.IDLE)
            telemetry.addData("CLOSE flower hive check", closeHiveWait.describe());
        telemetry.addData("Time since Start", "%.1f sec", secondsSinceStart());
        if (farHiveWait.getResult() != HiveUpWait2026.Result.IDLE) {
            telemetry.addData("Hive wait result / observation", "%s / %s",
                    farHiveWait.getResult(), farHiveWait.getLastObservation());
            telemetry.addData("Hive confirmed UP / settle", "%.2f / %.2f s",
                    farHiveWait.getContinuousUpSeconds(), HIVE_UP_SETTLE_SECONDS);
        }
        telemetry.addData("Garden recovery", gardenRecoveryStatus);
        telemetry.addData("Forced park at", "%.1f sec after Play",
                AUTON_DURATION_SECONDS - PARK_TIME_REMAINING_SECONDS);
        telemetry.addData(
                "First shot wait remaining",
                "%.1f sec",
                Math.max(0.0, firstShotDelaySeconds - secondsSinceStart())
        );
        telemetry.addData("Ball count",
                IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount());
        telemetry.addData("Follower busy", PedroComponent.follower().isBusy());
        telemetry.addData("X", "%.2f in", pose.getX());
        telemetry.addData("Y", "%.2f in", pose.getY());
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(pose.getHeading()));
        telemetry.addData("Shot sequence active", shotSequence.isActive());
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
        if (runningAutonomous != null) runningAutonomous.cancel();
        if (closeHiveWait.isWaiting()) {
            closeHiveWait.cancel(System.nanoTime());
            logging.event("CLOSE_FLOWER_HIVE_CHECK_CANCELLED", closeHiveWait.describe());
        }
        if (farHiveWait.isWaiting()) {
            farHiveWait.cancel(System.nanoTime());
            logging.event("HIVE_WAIT_CANCELLED", farHiveWait.describe());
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

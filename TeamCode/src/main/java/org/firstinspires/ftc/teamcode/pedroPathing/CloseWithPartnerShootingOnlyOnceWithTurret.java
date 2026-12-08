package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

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
 * Close start with a partner who shoots FAR once; help FAR, then return to CLOSE.
 * Owner: BioBuzz autonomous/pathing. Guide: doc/file-guides/CloseWithPartnerShootingOnlyOnceWithTurret.md.
 */
@Configurable
@Autonomous(name = "Start Close Partner Shoots Once With Turret", group = "Comp")
public class CloseWithPartnerShootingOnlyOnceWithTurret extends NextFTCOpMode {
    private final AutonomousHandoff2026 autonHandoff = new AutonomousHandoff2026();

    // Bounded alignment wait; encoder fallback can still shoot using servo commands.
    public static double TURRET_AIM_MAX_WAIT_SECONDS = 0.75;
    public static double GARDEN_INTAKE_WAIT_SECONDS = 1.0;
    public static double GARDEN_RETRY_WAIT_SECONDS = 0.5;
    public static double GARDEN_BACKUP_POWER = 0.5;
    public static double GARDEN_BACKUP_TIMEOUT_SECONDS = 1.0;
    public static double GARDEN_RETURN_TIMEOUT_SECONDS = 1.5;
    // Check the NEAR face before the first third-tip CLOSE volley (volley 3 overall).
    public static double CLOSE_HIVE_MAX_WAIT_SECONDS = 0.5;
    public static double CLOSE_HIVE_UP_SETTLE_SECONDS = 0.30;
    // D-pad Up: we are the FAR partner who shoots preloads once, then parks.
    public static double FAR_PARTNER_PRELOAD_RPM = 2945.0;
    public static boolean FAR_PARTNER_USE_HIVE_VISION_WAIT = true;
    public static double FAR_PARTNER_FIRST_SHOT_DELAY_SECONDS = 10.0;
    public static double FAR_PARTNER_HIVE_UP_SETTLE_SECONDS = 0.30;
    // Absolute time after Play, not an additional wait after shooting.
    public static double FAR_PARTNER_PARK_AT_SECONDS = 20.0;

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
    public static double SHOT_3_CLOSE_RPM = 2933.0;
    public static double SHOT_3_FAR_FALLBACK_RPM = 2945.0;
    public static double SHOT_4_CLOSE_RPM = 2933.0;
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
    private final Pose closeShootingFromFlower = poseFactory.of(42.92, 14.34, -110);
    private final Pose closeShootingFromFlowerControl1 = poseFactory.of(29.9379, 114.8049, 0);
    private final Pose closeShootingFromFlowerControl2 = poseFactory.of(24.3979, 38.0289, 0);
    private final Pose closeShootingFromFlowerSegment1Heading = poseFactory.of(42.92, 14.34, 90);
    private final Pose closeShootingFromFlowerSegment2Start = poseFactory.of(42.92, 14.34, 90);
    private final Pose closeShootingFromFlowerSegment2End = poseFactory.of(42.92, 14.34, 250);
    private final Pose closeShootingFromFlowerSegment3Heading = poseFactory.of(42.92, 14.34, 250);
    private final Pose flowerNearFromClose = poseFactory.of(13, 45.63, 180);
    private final Pose flowerNearFromCloseControl1 = poseFactory.of(48.13, 20.3, 0);
    private final Pose flowerNearFromCloseControl2 = poseFactory.of(36.85, 49.0427, 0);
    private final Pose flowerNearFromCloseSegment1Start = poseFactory.of(13, 45.63, 250);
    private final Pose flowerNearFromCloseSegment1End = poseFactory.of(13, 45.63, 180);
    private final Pose flowerNearFromCloseSegment2Heading = poseFactory.of(13, 45.63, 180);
    private final Pose closeShootingFromFlower_2Start = poseFactory.of(13, 45.63, 180);
    private final Pose closeShootingFromFlower_2 = poseFactory.of(42.924, 14.3419, 250);
    private final Pose closeShootingFromFlower_2Control1 = poseFactory.of(36.8512, 30, 0);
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

    public Path closeShootingFromFlower() {
        return Paths.curve(flowerFar, closeShootingFromFlowerControl1, closeShootingFromFlowerControl2, closeShootingFromFlower).heading(Interpolator.piecewise().until(0.6734, Interpolator.constant(closeShootingFromFlowerSegment1Heading)).until(0.8442, Interpolator.linear(closeShootingFromFlowerSegment2Start, closeShootingFromFlowerSegment2End)).until(1, Interpolator.constant(closeShootingFromFlowerSegment3Heading)));
    }

    public Path flowerNearFromClose() {
        return Paths.curve(closeShootingFromFlower, flowerNearFromCloseControl1, flowerNearFromCloseControl2, flowerNearFromClose).heading(Interpolator.piecewise().until(0.2086, Interpolator.linear(flowerNearFromCloseSegment1Start, flowerNearFromCloseSegment1End)).until(1, Interpolator.constant(flowerNearFromCloseSegment2Heading)));
    }

    public Path closeShootingFromFlower_2() {
        return Paths.curve(closeShootingFromFlower_2Start, closeShootingFromFlower_2Control1, closeShootingFromFlower_2).linear(closeShootingFromFlower_2Start, closeShootingFromFlower_2);
    }

    public Path parking() {
        return Paths.curve(parkingStart, parkingControl1, parking).linear(parkingStart, parking);
    }

    // Extra routes are separate from the pasteable normal-route section above.
    private final Pose closeToFarShootingControl1 = poseFactory.of(35, 20, 0);
    private final Pose closeToFarShootingControl2 = poseFactory.of(35, 85, 0);

    public Path closeToFarShooting() {
        return Paths.curve(closeShootingFromFlower, closeToFarShootingControl1,
                closeToFarShootingControl2, gardenToFarShooting)
                .linear(closeShootingFromFlower, gardenToFarShooting);
    }

    public Path parkingFromFar() {
        return Paths.line(gardenToFarShooting, parking).linear(gardenToFarShooting, parking);
    }

    private final Pose gardenBackup = poseFactory.of(7.5532, 13.3203, 270);

    public Path gardenBackup() {
        return line(gardenintakeFromClose, gardenBackup).constant(gardenintakeFromClose);
    }

    public Path gardenReturn() {
        return line(gardenBackup, gardenintakeFromClose).constant(gardenintakeFromClose);
    }

    // Shoot-once mode: same Start and parking location as Far With Partner With Turret.
    private final Pose farPartnerStart = poseFactory.of(62.5, 132, 90);
    private final Pose farPartnerParking = poseFactory.of(13, 119, 0);

    public Path farPartnerPark() {
        return Paths.line(farPartnerStart, farPartnerParking).linear(farPartnerStart, farPartnerParking);
    }

    private PathChain gardenPath, gardenBackupPath, gardenReturnPath, gardenToFarPath;
    private PathChain flowerFarPath, firstCloseReturnPath, flowerNearPath, closeReturnPath, parkingPath;
    private PathChain closeToFarPath, parkingFromFarPath;
    private PathChain farPartnerParkingPath;
    private boolean weAreShootOncePartner;
    private boolean waitUntil20ToPark;
    private long startPressedNanos;
    private double farPartnerParkAtSeconds = FAR_PARTNER_PARK_AT_SECONDS;
    private final HiveUpWait2026 farPartnerHiveWait = new HiveUpWait2026();
    private long turretAimWaitStartedNanos;
    private final HiveUpWait2026 closeHiveWait = new HiveUpWait2026();
    private boolean fallbackToFar = true;

    private boolean autonStarted;
    private int loggedHiveStateChanges;
    private enum AutonStage {
        READY,
        SPIN_UP,
        SHOOT_PRELOADS,
        WAIT_FOR_PARTNER,
        WAIT_TO_PARK,
        DRIVE_TO_GARDEN,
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

    public CloseWithPartnerShootingOnlyOnceWithTurret() {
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
        weAreShootOncePartner = false;
        waitUntil20ToPark = false;
        startPressedNanos = 0L;
        farPartnerParkAtSeconds = FAR_PARTNER_PARK_AT_SECONDS;
        farPartnerHiveWait.reset();
        HiveUpWait2026.validateSettings(FAR_PARTNER_FIRST_SHOT_DELAY_SECONDS, FAR_PARTNER_HIVE_UP_SETTLE_SECONDS);
        if (!Double.isFinite(FAR_PARTNER_PARK_AT_SECONDS) || FAR_PARTNER_PARK_AT_SECONDS < 0
                || FAR_PARTNER_PARK_AT_SECONDS >= 30)
            throw new IllegalArgumentException("FAR_PARTNER_PARK_AT_SECONDS must be finite and in [0,30)");
        HiveUpWait2026.validateSettings(CLOSE_HIVE_MAX_WAIT_SECONDS,
                CLOSE_HIVE_UP_SETTLE_SECONDS);
        closeHiveWait.reset();
        fallbackToFar = true;
        AutonomousShooterRpm2026.validateFixedTargets(SHOT_1_PRELOAD_RPM, SHOT_2_FAR_RPM, SHOT_3_CLOSE_RPM, SHOT_3_FAR_FALLBACK_RPM, SHOT_4_CLOSE_RPM, FAR_PARTNER_PRELOAD_RPM);
        AutonomousShooterRpm2026.validateConfiguration(USE_SHOT_MAP);
        logging.registerConfigurationClass(ShotTable.class);
        HiveVisionSubsystem2026.INSTANCE.setRobotYSupplier(() -> PedroComponent.follower().getPose().getY());
        if (!TurretSubsystem2026.INSTANCE.usesTurretAim()) {
            throw new IllegalArgumentException("CloseWithPartnerShootingOnlyOnceWithTurret requires turret MODE=TRACKING");
        }
        if (!Double.isFinite(TURRET_AIM_MAX_WAIT_SECONDS) || TURRET_AIM_MAX_WAIT_SECONDS < 0) {
            throw new IllegalArgumentException("Turret aim wait must be finite and nonnegative");
        }
        logging.registerConfigurationClass(CloseWithPartnerShootingOnlyOnceWithTurret.class);
        AutonomousShooterStartup2026.validateConfiguration(SHOOTER_SPINUP_SECONDS);
        startupReady.reset();
        logging.registerConfigurationClass(AutonomousShooterStartup2026.class);
        shooterRpm.reset(openingFixedRpm(), USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
        TurretSubsystem2026.INSTANCE.prepareAutonomous();
        autonStarted = false;
        autonStage = AutonStage.READY;
        stageStartNanos = 0L;
        LEDControlSubsystem2026.INSTANCE.clearStagePulse();
        GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;

        // Clear any handoff left from an earlier run. This autonomous publishes
        // a fresh final pose only after Play has actually been pressed.
        GlobalRobotData.clearAutonomousReference();

        ShooterSubsystem2026.INSTANCE.stop();
        IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        FlowerIntakeSubsystem2026.INSTANCE.moveUp();
        shotSequence.reset();
        autonomousShots.prepareGateDuringInit();
        logging.registerConfigurationClass(AutonomousShotCoordinator2026.class);

        PedroComponent.follower().setStartingPose(selectedStartPose());
        buildPaths();
    }

    private void buildPaths() {
        farPartnerParkingPath = PedroComponent.follower().pathBuilder().addPath(farPartnerPark()).build();
        gardenPath = PedroComponent.follower().pathBuilder().addPath(gardenintakeFromClose())
                .addParametricCallback(GARDEN_SLOW_START, () ->
                        PedroComponent.follower().setMaxPowerScaling(GARDEN_SLOW_POWER)).build();
        gardenBackupPath = PedroComponent.follower().pathBuilder().addPath(gardenBackup()).build();
        gardenReturnPath = PedroComponent.follower().pathBuilder().addPath(gardenReturn()).build();
        gardenToFarPath = PedroComponent.follower().pathBuilder().addPath(gardenToFarShooting()).build();
        flowerFarPath = PedroComponent.follower().pathBuilder().addPath(flowerFar()).build();
        firstCloseReturnPath = PedroComponent.follower().pathBuilder().addPath(closeShootingFromFlower()).build();
        flowerNearPath = PedroComponent.follower().pathBuilder().addPath(flowerNearFromClose()).build();
        closeReturnPath = PedroComponent.follower().pathBuilder().addPath(closeShootingFromFlower_2()).build();
        parkingPath = PedroComponent.follower().pathBuilder().addPath(parking()).build();
        closeToFarPath = PedroComponent.follower().pathBuilder().addPath(closeToFarShooting()).build();
        parkingFromFarPath = PedroComponent.follower().pathBuilder().addPath(parkingFromFar()).build();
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
        return weAreShootOncePartner ? farPartnerShootOnceSequence() : closePartnerSequence();
    }

    private Command closePartnerSequence() {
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
                enterStage(AutonStage.SHOOT),
                shoot(0.5),

                enterStage(AutonStage.DRIVE_TO_FLOWER),
                collectFlower(flowerFarPath, 2.5),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_3_CLOSE_RPM)),
                returnFromFlower(firstCloseReturnPath),
                waitForCloseHiveUpOrTimeout(),
                new IfElseCommand(this::thirdTipHiveReady,
                        closeVolleysAndPark(), farFallbackShotAndPark())
        );
    }

    private Command farPartnerShootOnceSequence() {
        return new SequentialGroup(
                enterStage(AutonStage.SPIN_UP),
                new InstantCommand(() -> {
                    startupReady.start(System.nanoTime(), SHOOTER_SPINUP_SECONDS);
                    shooterRpm.start(FAR_PARTNER_PRELOAD_RPM, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP,
                            PedroComponent.follower().getPose(), USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
                }),
                enterStage(AutonStage.WAIT_FOR_PARTNER),
                waitForFarHiveUpOrTimeout(),
                waitForOpeningShooter(),
                enterStage(AutonStage.SHOOT_PRELOADS),
                shoot(0.5, shooterRpm::finishFirstVolley),
                new IfElseCommand(() -> waitUntil20ToPark, waitForFarPartnerParkTime(),
                        new InstantCommand(() -> {})),
                parkFrom(farPartnerParkingPath)
        );
    }

    private Command waitForFarHiveUpOrTimeout() {
        return HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeout(
                "FAR_PARTNER_ONCE_TIP_2", farPartnerHiveWait, Face.FAR,
                () -> startPressedNanos, () -> FAR_PARTNER_FIRST_SHOT_DELAY_SECONDS,
                () -> FAR_PARTNER_HIVE_UP_SETTLE_SECONDS, () -> FAR_PARTNER_USE_HIVE_VISION_WAIT,
                logging::event);
    }

    private Command waitForFarPartnerParkTime() {
        return new SequentialGroup(
                enterStage(AutonStage.WAIT_TO_PARK),
                new WaitUntil(() -> !shotSequence.isActive()),
                new InstantCommand(() -> {
                    ShooterSubsystem2026.INSTANCE.stop();
                    IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
                    logging.event("FAR_PARTNER_PARK_WAIT", "park_at_s=" + farPartnerParkAtSeconds);
                }),
                new WaitUntil(this::farPartnerParkTimeReached)
        );
    }

    private boolean farPartnerParkTimeReached() {
        return secondsSinceStart() >= farPartnerParkAtSeconds;
    }

    private double secondsSinceStart() {
        return startPressedNanos == 0L ? 0.0 : (System.nanoTime() - startPressedNanos) / 1e9;
    }

    private Pose selectedStartPose() {
        return weAreShootOncePartner ? farPartnerStart : start;
    }

    private double openingFixedRpm() {
        return weAreShootOncePartner ? FAR_PARTNER_PRELOAD_RPM : SHOT_1_PRELOAD_RPM;
    }

    /** Init only. Reset the pose once per role change, never repeatedly while D-pad is held. */
    private void updatePlanSelections(boolean up, boolean down, boolean left, boolean right) {
        boolean selected = up ? true : down ? false : weAreShootOncePartner;
        if (selected != weAreShootOncePartner) {
            weAreShootOncePartner = selected;
            PedroComponent.follower().setStartingPose(selectedStartPose());
            shooterRpm.reset(openingFixedRpm(), USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
            startupReady.reset();
        }
        if (weAreShootOncePartner) {
            if (left) waitUntil20ToPark = false;
            else if (right) waitUntil20ToPark = true;
        }
    }

    private boolean thirdTipHiveReady() {
        return closeHiveWait.getResult() == HiveUpWait2026.Result.VISION_UP_SETTLED;
    }

    private Command closeVolleysAndPark() {
        return new SequentialGroup(
                enterStage(AutonStage.SHOOT),
                shoot(0.5),
                enterStage(AutonStage.DRIVE_TO_FLOWER),
                // TODO: Add a timeout for the near-flower approach from CLOSE after field testing.
                collectFlower(flowerNearPath, Double.POSITIVE_INFINITY),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_4_CLOSE_RPM)),
                returnFromFlower(closeReturnPath),
                // NEAR was already confirmed UP; no second hive check before this volley.
                enterStage(AutonStage.SHOOT),
                shoot(0.5),
                parkFrom(parkingPath)
        );
    }

    private Command farFallbackShotAndPark() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_3_FAR_FALLBACK_RPM)),
                new FollowPath(closeToFarPath),
                enterStage(AutonStage.SHOOT),
                shoot(0.5),
                parkFrom(parkingFromFarPath)
        );
    }

    private Command parkFrom(PathChain path) {
        return new SequentialGroup(
                enterStage(AutonStage.PARK),
                new FollowPath(path),
                new WaitUntil(() -> !shotSequence.isActive()),
                new InstantCommand(() -> ShooterSubsystem2026.INSTANCE.stop()),
                new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake()),
                enterStage(AutonStage.DONE)
        );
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
                fallbackToFar = true;
                closeHiveWait.startSnapshotCheck(stageStartNanos,
                        CLOSE_HIVE_MAX_WAIT_SECONDS, CLOSE_HIVE_UP_SETTLE_SECONDS);
                logging.event("PARTNER_ONCE_CLOSE_HIVE_CHECK_START", closeHiveWait.describe());
                update();
            }
            @Override public void update() {
                if (done) return;
                HiveVisionSubsystem2026 hive = HiveVisionSubsystem2026.INSTANCE;
                closeHiveWait.update(System.nanoTime(), HiveUpWait2026.Observation.valueOf(
                        hive.getCurrentConfirmedState(Face.NEAR).name()), hive.getConfirmedUpSinceNanos(Face.NEAR));
                if (!closeHiveWait.isFinished()) return;
                fallbackToFar = closeHiveWait.getResult() != HiveUpWait2026.Result.VISION_UP_SETTLED;
                done = true;
                logging.event("PARTNER_ONCE_SHOT_ROUTE", "source=LIMELIGHT face=NEAR shoot_third_volley_far="
                        + fallbackToFar + " skip_near_flower=" + fallbackToFar + " "
                        + closeHiveWait.describe() + " " + hive.describe());
            }
            @Override public boolean isDone() { return done; }
            @Override public void stop(boolean interrupted) {
                done = true;
                if (interrupted && closeHiveWait.isWaiting()) {
                    closeHiveWait.cancel(System.nanoTime());
                    logging.event("PARTNER_ONCE_HIVE_CHECK_CANCELLED", closeHiveWait.describe());
                }
            }
        }.named("Check CLOSE hive before third-tip volley");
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

    private void addHiveTelemetry() {
        HiveVisionSubsystem2026.INSTANCE.addTelemetry(telemetry);
    }

    private void logHiveStateChange() {
        HiveVisionSubsystem2026 hive = HiveVisionSubsystem2026.INSTANCE;
        if (hive.getStateChangeCount() == loggedHiveStateChanges) return;
        loggedHiveStateChanges = hive.getStateChangeCount();
        logging.event("HIVE_STATE", hive.describe());
    }

    private void addPlanTelemetry() {
        telemetry.addData("Role (dpad Up / Down)", weAreShootOncePartner
                ? "WE shoot once from FAR" : "PARTNER shoots once; we run CLOSE route");
        if (weAreShootOncePartner) {
            telemetry.addData("Parking (dpad Left / Right)", waitUntil20ToPark
                    ? String.format("Wait until %.1f sec after Play", FAR_PARTNER_PARK_AT_SECONDS)
                    : "Immediately after shooting");
            telemetry.addData("FAR preload RPM", "%.0f", FAR_PARTNER_PRELOAD_RPM);
            telemetry.addData("FAR first-shot timer / UP settle", "%.2f / %.2f sec",
                    FAR_PARTNER_FIRST_SHOT_DELAY_SECONDS, FAR_PARTNER_HIVE_UP_SETTLE_SECONDS);
            if (autonStarted) telemetry.addData("Seconds after Play", "%.2f", secondsSinceStart());
            if (farPartnerHiveWait.getResult() != HiveUpWait2026.Result.IDLE)
                telemetry.addData("FAR opening hive wait", farPartnerHiveWait.describe());
            return;
        }
        telemetry.addData("Partner", "One FAR volley, then parks");
        telemetry.addData("CLOSE hive maximum check / UP settle", "%.2f / %.2f sec",
                CLOSE_HIVE_MAX_WAIT_SECONDS, CLOSE_HIVE_UP_SETTLE_SECONDS);
        if (closeHiveWait.getResult() != HiveUpWait2026.Result.IDLE) {
            telemetry.addData("Third-volley hive decision", closeHiveWait.describe());
            telemetry.addData("Route", fallbackToFar ? "FAR help then park; skip near flower" : "CLOSE then near flower / CLOSE / park");
        }
    }

    @Override
    public void onWaitForStart() {
        autonomousShots.prepareGateDuringInit();
        updatePlanSelections(gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);
        if (gamepad1.x) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.BLUE;
        } else if (gamepad1.b) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;
        }
        telemetry.addData("Alliance (X = BLUE, B = RED)", GlobalRobotData.allianceSide);
        addHiveTelemetry();
        TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);
        Pose pose = PedroComponent.follower().getPose();
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        addStageTelemetry();
        telemetry.addData("Plan", weAreShootOncePartner ? "FAR preloads only -> selected park time -> park"
                : "close preloads -> garden -> FAR help -> far flower -> CLOSE hive check -> close flower / CLOSE OR FAR fallback -> park");
        addPlanTelemetry();
        telemetry.addLine("Hello Pickle of the robot");
        telemetry.addLine("This is an Mr. Todone Speaking,");
        telemetry.addLine("----------------------------------------------");
        telemetry.addLine(
                GlobalRobotData.allianceSide == GlobalRobotData.COLOR.BLUE
                        ? "Favorite fruit: Blueberries!!! (Blue)"
                        : "Favorite fruit: Raspberries!!! (Red)"
        );
        telemetry.addData("Fixed RPMs: shots 1 / 2 / 3", "%.0f / %.0f / %.0f",
                SHOT_1_PRELOAD_RPM, SHOT_2_FAR_RPM, SHOT_3_CLOSE_RPM);
        telemetry.addData("Fixed RPMs: shot 3 FAR fallback / shot 4 CLOSE", "%.0f / %.0f",
                SHOT_3_FAR_FALLBACK_RPM, SHOT_4_CLOSE_RPM);
        telemetry.addData("Minimum spin-up wait", "%.2f sec", SHOOTER_SPINUP_SECONDS);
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
        logging.start(getClass().getSimpleName(), "AUTO", shotSequence, true);
        startPressedNanos = System.nanoTime();
        farPartnerParkAtSeconds = FAR_PARTNER_PARK_AT_SECONDS;
        autonStarted = true;
        logging.event("PARTNER_ONCE_PLAN", "we_shoot_once=" + weAreShootOncePartner
                + " wait_to_park=" + waitUntil20ToPark + " park_at_s=" + farPartnerParkAtSeconds);
        loggedHiveStateChanges = -1;
        updateTurretAim(PedroComponent.follower().getPose());
        autonomousSequence().schedule();
    }

    @Override
    public void onUpdate() {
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
                weAreShootOncePartner ? "WE_SHOOT_FAR_ONCE;wait_to_park=" + waitUntil20ToPark
                        : "PARTNER_SHOOTS_FAR_ONCE;third_volley_far=" + fallbackToFar,
                shooterRpm.getMode(USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose));
        logHiveStateChange();
        logging.addTelemetry(telemetry);
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        addHiveTelemetry();

        addStageTelemetry();
        addPlanTelemetry();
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
        HiveVisionSubsystem2026.INSTANCE.setClearHiveView(false);
        if (farPartnerHiveWait.isWaiting()) {
            farPartnerHiveWait.cancel(System.nanoTime());
            logging.event("HIVE_WAIT_CANCELLED", farPartnerHiveWait.describe());
        }
        if (closeHiveWait.isWaiting()) {
            closeHiveWait.cancel(System.nanoTime());
            logging.event("PARTNER_ONCE_HIVE_CHECK_CANCELLED", closeHiveWait.describe());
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

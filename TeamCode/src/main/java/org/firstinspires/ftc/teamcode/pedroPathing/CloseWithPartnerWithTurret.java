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
 * Close-side partner strategies with a rear-zero tracking turret.
 * Owner: BioBuzz autonomous/pathing. File guide: doc/file-guides/CloseWithPartnerWithTurret.md.
 *
 * <p>Vision mode automatically waits for CLOSE UP, or helps FAR at the deadline after Play.</p>
 * <p>With vision disabled: D-pad up/down selects help/trust, left/right adjusts the preload-relative delay.</p>
 */
@Configurable
@Autonomous(name = "Start Close With Partner With Turret", group = "Comp")
public class CloseWithPartnerWithTurret extends NextFTCOpMode {
    private final AutonomousHandoff2026 autonHandoff = new AutonomousHandoff2026();

    // False preserves the tested fixed targets. True follows TeleOp's live regression/targets.
    public static boolean USE_DISTANCE_BASED_RPM = false;
    // Shared TeleOp RPM/feed map takes priority over regression; independent of ShotTable.ENABLED.
    public static boolean USE_SHOT_MAP = false;
    // Optional fixed opening RPM instead of the shared shot map/regression.
    public static boolean USE_FIRST_SHOT_LOW_RPM_OVERRIDE = true;

    // Independent fixed RPMs for this opmode, numbered by volley (including preloads).
    // Used when map/regression is off, and as each volley's fixed fallback.
    public static double SHOT_1_PRELOAD_RPM = 2985.0;
    public static double HELP_SHOT_2_FAR_RPM = 2945.0;
    public static double HELP_SHOT_3_CLOSE_RPM = 2933.0;
    public static double TRUST_SHOT_2_CLOSE_RPM = 2933.0;
    public static double TRUST_SHOT_3_CLOSE_RPM = 2933.0;
    // Optional minimum wait from shooter start, alongside RPM readiness.
    public static double SHOOTER_SPINUP_SECONDS = 0.0;
    public static double FLOWERY_WAIT_SECONDS = 1.0;
    // Same corner/intake direction as Close Alone With Turret; full load skips all remaining pickup steps.
    public static double GARDEN_APPROACH_TIMEOUT_SECONDS = 2.0;
    public static double GARDEN_SLOW_START = 0.75;
    public static double GARDEN_SLOW_POWER = 0.40;

    public static double GARDEN_INTAKE_WAIT_SECONDS = 1.0;
    public static double GARDEN_RETRY_WAIT_SECONDS = 0.5;
    public static double GARDEN_BACKUP_POWER = 0.5;
    public static double GARDEN_BACKUP_TIMEOUT_SECONDS = 1.0;
    public static double GARDEN_RETURN_TIMEOUT_SECONDS = 1.5;

    public static double DEFAULT_PARTNER_DELAY_SECONDS = 17.0;
    public static double PARTNER_DELAY_STEP_SECONDS = 2.0;
    public static double MAX_PARTNER_DELAY_SECONDS = 25.0;
    // Vision mode chooses CLOSE vs helping FAR during the run; manual mode uses the Init strategy.
    public static double PARTNER_HELP_DEADLINE_SECONDS = 23.0;
    public static boolean USE_HIVE_VISION_WAIT = true;
    public static double HIVE_UP_SETTLE_SECONDS = 0.10;

    // After the near flower pickup (trust partner), the final close shot is
    // only attempted if fewer than this many seconds have passed since Start.
    public static double LATEST_FINAL_CLOSE_SHOT_START_SECONDS = 25.0;

    public static double TURRET_AIM_MAX_WAIT_SECONDS = 0.75;

    private static final int FULL_BALL_COUNT = 4;

    // -------------------------------------------------------------------------
    // PEDRO VISUALIZER POSES
    // -------------------------------------------------------------------------
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.178, 8.75, 270);
    private final Pose farShooting = poseFactory.of(35, 120, 117);
    private final Pose gardenintakeFromClose = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseControl1 = poseFactory.of(31.5941, 24.4275, 0);
    private final Pose gardenintakeFromCloseControl2 = poseFactory.of(9.9048, 21.8446, 0);
    private final Pose gardenintakeFromCloseSegment1Start = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseSegment1End = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseSegment3Start = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseSegment3End = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenintakeFromCloseSegment2Heading = poseFactory.of(7.5, 6.33, 270);
    private final Pose gardenBackup = poseFactory.of(7.5532, 13.3203, 270);
    private final Pose gardenReturn = poseFactory.of(7.5, 6.33, 270);
    private final Pose closeShoot2Start = poseFactory.of(7.5, 6.33, 270);
    private final Pose closeShoot2 = poseFactory.of(42.924, 14.3419, 250);
    private final Pose closeShoot2Control1 = poseFactory.of(11.0166, 33.287, 0);
    private final Pose flowerNearFromClose = poseFactory.of(13, 45.633, 180);
    private final Pose flowerNearFromCloseControl1 = poseFactory.of(48.1286, 20.3037, 0);
    private final Pose flowerNearFromCloseControl2 = poseFactory.of(36.8512, 49.0427, 0);
    private final Pose flowerNearFromCloseSegment1Start = poseFactory.of(13, 45.633, 250);
    private final Pose flowerNearFromCloseSegment1End = poseFactory.of(13, 45.633, 180);
    private final Pose flowerNearFromCloseSegment2Start = poseFactory.of(13, 45.633, 180);
    private final Pose flowerNearFromCloseSegment2End = poseFactory.of(13, 45.633, 180);
    private final Pose flowerNearFromCloseSegment3Heading = poseFactory.of(13, 45.633, 180);
    private final Pose closeShoot3FromFlowerNearStart = poseFactory.of(13, 45.633, 180);
    private final Pose closeShoot3FromFlowerNear = poseFactory.of(42.924, 14.3419, 250);
    private final Pose closeShoot3FromFlowerNearControl1 = poseFactory.of(36.8512, 30, 0);
    private final Pose parkingStart = poseFactory.of(42.924, 14.3419, 250);
    private final Pose parking = poseFactory.of(13, 95.3931, 0);
    private final Pose parkingControl1 = poseFactory.of(8.1788, 74.5683, 0);
    private final Pose parkingFromFlowerNearStart = poseFactory.of(14, 45.633, 180);
    private final Pose parkingFromFlowerNear = poseFactory.of(13, 95.3931, 0);

    // Both garden exits share the team's looping departure control point below.
    private final Pose gardenToFarShootingControl2 = poseFactory.of(35, 85, 0);
    private final Pose gardenToFarSegment1Start = poseFactory.of(35, 120, 270);
    private final Pose gardenToFarSegment1End = poseFactory.of(35, 120, 270);
    private final Pose gardenToFarSegment2Start = poseFactory.of(35, 120, 270);
    private final Pose gardenToFarSegment2End = poseFactory.of(35, 120, 117);
    private final Pose gardenToFarSegment3Heading = poseFactory.of(35, 120, 117);
    private final Pose flowerNearFromFarControl1 = poseFactory.of(33.0104, 80.6213, 0);
    private final Pose flowerNearFromFarControl2 = poseFactory.of(36.8512, 49.0427, 0);
    private final Pose flowerNearFromFarHeadingStart = poseFactory.of(14, 45.633, 117);
    private final Pose flowerNearFromFarHeadingEnd = poseFactory.of(14, 45.633, 180);

    public Path gardenToFarShooting() {
        return Paths.curve(gardenintakeFromClose, closeShoot2Control1, gardenToFarShootingControl2, farShooting)
                .heading(Interpolator.piecewise()
                        .until(0.6752, Interpolator.linear(gardenToFarSegment1Start, gardenToFarSegment1End))
                        .until(0.8376, Interpolator.linear(gardenToFarSegment2Start, gardenToFarSegment2End))
                        .until(1, Interpolator.constant(gardenToFarSegment3Heading)));
    }

    public Path flowerNearFromFar() {
        return Paths.curve(farShooting, flowerNearFromFarControl1, flowerNearFromFarControl2, flowerNearFromClose)
                .heading(Interpolator.piecewise()
                        .until(0.7896, Interpolator.linear(flowerNearFromFarHeadingStart, flowerNearFromFarHeadingEnd))
                        .until(1, Interpolator.constant(flowerNearFromFarHeadingEnd)));
    }

    public Path gardenintakeFromClose() {
        return Paths.curve(start, gardenintakeFromCloseControl1, gardenintakeFromCloseControl2, gardenintakeFromClose).heading(Interpolator.piecewise().until(0.5783, Interpolator.linear(gardenintakeFromCloseSegment1Start, gardenintakeFromCloseSegment1End)).until(0.8468, Interpolator.constant(gardenintakeFromCloseSegment2Heading)).until(1, Interpolator.linear(gardenintakeFromCloseSegment3Start, gardenintakeFromCloseSegment3End)));
    }

    public Path gardenBackup() {
        return Paths.line(gardenintakeFromClose, gardenBackup).constant(gardenBackup);
    }

    public Path gardenReturn() {
        return Paths.line(gardenBackup, gardenReturn).constant(gardenReturn);
    }

    public Path closeShoot2() {
        return Paths.curve(closeShoot2Start, closeShoot2Control1, closeShoot2).linear(closeShoot2Start, closeShoot2);
    }

    public Path flowerNearFromClose() {
        return Paths.curve(closeShoot2, flowerNearFromCloseControl1, flowerNearFromCloseControl2, flowerNearFromClose).heading(Interpolator.piecewise().until(0.2095, Interpolator.linear(flowerNearFromCloseSegment1Start, flowerNearFromCloseSegment1End)).until(0.7896, Interpolator.linear(flowerNearFromCloseSegment2Start, flowerNearFromCloseSegment2End)).until(1, Interpolator.constant(flowerNearFromCloseSegment3Heading)));
    }

    public Path closeShoot3FromFlowerNear() {
        return Paths.curve(closeShoot3FromFlowerNearStart, closeShoot3FromFlowerNearControl1, closeShoot3FromFlowerNear).linear(closeShoot3FromFlowerNearStart, closeShoot3FromFlowerNear);
    }

    public Path parking() {
        return Paths.curve(parkingStart, parkingControl1, parking).linear(parkingStart, parking);
    }

    // After the automatic partner deadline, cross using the tested left-side corridor.
    private final Pose closeToFarShootingControl1 = poseFactory.of(35, 20, 0);
    private final Pose closeToFarShootingControl2 = poseFactory.of(35, 85, 0);

    public Path closeToFarShooting() {
        return Paths.curve(closeShoot2, closeToFarShootingControl1, closeToFarShootingControl2, farShooting)
                .linear(closeShoot2, farShooting);
    }

    public Path parkingFromFar() {
        return Paths.line(farShooting, parking).linear(farShooting, parking);
    }

    public Path parkingFromFlowerNear() {
        return Paths.line(parkingFromFlowerNearStart, parkingFromFlowerNear).linear(parkingFromFlowerNearStart, parkingFromFlowerNear);
    }

    // -------------------------------------------------------------------------
    // PEDRO VISUALIZER PATH FIELDS
    // -------------------------------------------------------------------------
    private PathChain gardenToFarPath;
    private PathChain closeToFarPath, parkingFromFarPath;
    private PathChain flowerNearFromFarPath;
    private PathChain gardenintakeFromClosePath;
    private PathChain gardenBackupPath;
    private PathChain gardenReturnPath;
    private PathChain closeshoot2Path;
    private PathChain flowerNearFromClosePath;
    private PathChain closeShoot3FromFlowerNearPath;
    private PathChain parkingPath;
    private PathChain parkingFromFlowerNearPath;

    private boolean autonStarted;
    private int loggedHiveStateChanges;
    private boolean helpShootFar;
    private boolean useVisionPlan = USE_HIVE_VISION_WAIT;
    private double partnerDelaySeconds;
    private boolean previousDpadLeft;
    private boolean previousDpadRight;
    private long firstVolleyDoneNanos;
    private long startPressedNanos;
    private long turretAimWaitStartedNanos;

    private enum AutonStage {
        READY,
        SPIN_UP,
        SHOOT_PRELOADS,
        DRIVE_TO_FLOWER,
        COLLECT,
        DRIVE_TO_GARDEN,
        GARDEN_RETRY,
        DRIVE_TO_SHOOT,
        WAIT_FOR_PARTNER,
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
    private final HiveUpWait2026 partnerHiveWait = new HiveUpWait2026();
    private final RobotLogging2026 logging = new RobotLogging2026();
    private final AutonomousShotCoordinator2026 autonomousShots =
            new AutonomousShotCoordinator2026(shotSequence, shooterRpm, logging);

    public CloseWithPartnerWithTurret() {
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
            throw new IllegalArgumentException("CloseWithPartnerWithTurret requires turret MODE=TRACKING");
        }
        if (!Double.isFinite(TURRET_AIM_MAX_WAIT_SECONDS) || TURRET_AIM_MAX_WAIT_SECONDS < 0) {
            throw new IllegalArgumentException("Turret aim wait must be finite and nonnegative");
        }
        AutonomousShooterRpm2026.validateFixedTargets(SHOT_1_PRELOAD_RPM, HELP_SHOT_2_FAR_RPM, HELP_SHOT_3_CLOSE_RPM, TRUST_SHOT_2_CLOSE_RPM, TRUST_SHOT_3_CLOSE_RPM);
        AutonomousShooterRpm2026.validateConfiguration(USE_SHOT_MAP);
        logging.registerConfigurationClass(ShotTable.class);
        HiveVisionSubsystem2026.INSTANCE.setRobotYSupplier(() -> PedroComponent.follower().getPose().getY());
        AutonomousShooterStartup2026.validateConfiguration(SHOOTER_SPINUP_SECONDS);
        startupReady.reset();
        logging.registerConfigurationClass(AutonomousShooterStartup2026.class);
        shooterRpm.reset(SHOT_1_PRELOAD_RPM, USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
        TurretSubsystem2026.INSTANCE.prepareAutonomous();
        autonStarted = false;
        helpShootFar = false;
        useVisionPlan = USE_HIVE_VISION_WAIT;
        partnerDelaySeconds = DEFAULT_PARTNER_DELAY_SECONDS;
        HiveUpWait2026.validateSettings(partnerDelaySeconds, HIVE_UP_SETTLE_SECONDS);
        HiveUpWait2026.validateSettings(PARTNER_HELP_DEADLINE_SECONDS, HIVE_UP_SETTLE_SECONDS);
        partnerHiveWait.reset();
        previousDpadLeft = false;
        previousDpadRight = false;
        firstVolleyDoneNanos = 0L;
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
        closeToFarPath = PedroComponent.follower().pathBuilder().addPath(closeToFarShooting()).build();
        parkingFromFarPath = PedroComponent.follower().pathBuilder().addPath(parkingFromFar()).build();
        gardenToFarPath = PedroComponent.follower().pathBuilder()
                .addPath(gardenToFarShooting())
                .build();

        flowerNearFromFarPath = PedroComponent.follower().pathBuilder()
                .addPath(flowerNearFromFar())
                .build();

        gardenintakeFromClosePath = PedroComponent.follower().pathBuilder()
                .addPath(gardenintakeFromClose())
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

        parkingPath = PedroComponent.follower().pathBuilder()
                .addPath(parking())
                .build();

        parkingFromFlowerNearPath = PedroComponent.follower().pathBuilder()
                .addPath(parkingFromFlowerNear())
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
                shootPreloads(),
                useVisionPlan ? automaticPartnerSequence() : manualPartnerSequence()
        );
    }

    private Command manualPartnerSequence() {
        return helpShootFar ? helpShootFarSequence() : trustPartnerSequence();
    }

    private Command parkFrom(PathChain parkPath) {
        return new SequentialGroup(
                enterStage(AutonStage.PARK),
                new InstantCommand(() ->
                        FlowerIntakeSubsystem2026.INSTANCE.moveUp()),
                new FollowPath(parkPath),
                new WaitUntil(() -> !shotSequence.isActive()),
                new InstantCommand(() -> ShooterSubsystem2026.INSTANCE.stop()),
                new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake()),
                enterStage(AutonStage.DONE)
        );
    }

    private Command shootPreloads() {
        return new SequentialGroup(
                enterStage(AutonStage.SPIN_UP),
                new InstantCommand(() -> {
                    startupReady.start(System.nanoTime(), SHOOTER_SPINUP_SECONDS);
                    shooterRpm.start(
                            SHOT_1_PRELOAD_RPM,
                            USE_DISTANCE_BASED_RPM, USE_SHOT_MAP,
                            PedroComponent.follower().getPose(),
                            USE_FIRST_SHOT_LOW_RPM_OVERRIDE
                    );
                }),
                waitForOpeningShooter(),
                enterStage(AutonStage.SHOOT_PRELOADS),
                shoot(0.8, () -> {
                    shooterRpm.finishFirstVolley();
                    firstVolleyDoneNanos = System.nanoTime();
                    startShooter(!useVisionPlan && helpShootFar
                            ? HELP_SHOT_2_FAR_RPM : TRUST_SHOT_2_CLOSE_RPM);
                })
        );
    }

    private Command helpShootFarSequence() {
        return new SequentialGroup(
                // Garden first on both close-start strategies. Help still shoots FAR then CLOSE.
                collectFromGarden(gardenintakeFromClosePath),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(HELP_SHOT_2_FAR_RPM)),
                new FollowPath(gardenToFarPath),
                enterStage(AutonStage.SHOOT),
                shoot(0.8),

                enterStage(AutonStage.DRIVE_TO_FLOWER),
                collectUntilFull(new SequentialGroup(
                        new ParallelGroup(
                                // TODO: Add a timeout for the near-flower approach from the far shooting spot.
                                new FollowPath(flowerNearFromFarPath),
                                new InstantCommand(() -> IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                                new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveDown())),
                        enterStage(AutonStage.COLLECT),
                        new Delay(FLOWERY_WAIT_SECONDS))),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(HELP_SHOT_3_CLOSE_RPM)),
                new ParallelGroup(
                        new FollowPath(closeShoot3FromFlowerNearPath),
                        new SequentialGroup(new Delay(0.5),
                                new InstantCommand(() -> FlowerIntakeSubsystem2026.INSTANCE.moveUp()))),
                settleBeforeShot(4.75),
                enterStage(AutonStage.SHOOT),
                shoot(0.8),
                parkFrom(parkingPath)
        );
    }

    private Command trustPartnerSequence() {
        return new SequentialGroup(
                prepareClosePartnerShot(),
                waitForHiveUpOrPartnerTimeout(),
                closeAfterPartnerReadySequence()
        );
    }

    private Command prepareClosePartnerShot() {
        return new SequentialGroup(
                collectFromGarden(gardenintakeFromClosePath),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(TRUST_SHOT_2_CLOSE_RPM)),
                new FollowPath(closeshoot2Path),
                settleBeforeShot(0.75),
                enterStage(AutonStage.WAIT_FOR_PARTNER)
        );
    }

    private Command automaticPartnerSequence() {
        return new SequentialGroup(
                prepareClosePartnerShot(),
                waitForPartnerUpOrHelpDeadline(),
                new InstantCommand(() -> logging.event("PARTNER_STRATEGY_DECISION",
                        "source=LIMELIGHT help_far=" + !partnerConfirmedUp()
                                + " deadline_since_play_s=" + PARTNER_HELP_DEADLINE_SECONDS
                                + " " + partnerHiveWait.describe())),
                new IfElseCommand(this::partnerConfirmedUp,
                        closeAfterPartnerReadySequence(), helpFarAfterDeadlineSequence())
        );
    }

    private boolean partnerConfirmedUp() {
        return partnerHiveWait.getResult() == HiveUpWait2026.Result.VISION_UP_SETTLED;
    }

    private Command helpFarAfterDeadlineSequence() {
        return new SequentialGroup(
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(HELP_SHOT_2_FAR_RPM)),
                new FollowPath(closeToFarPath),
                enterStage(AutonStage.SHOOT),
                autonomousShots.farHelpShot(shoot(0.8), this::secondsSinceStart),
                parkFrom(parkingFromFarPath)
        );
    }

    private Command closeAfterPartnerReadySequence() {
        return new SequentialGroup(
                enterStage(AutonStage.SHOOT),
                shoot(0.8),

                enterStage(AutonStage.DRIVE_TO_FLOWER),
                collectUntilFull(new SequentialGroup(
                    new ParallelGroup(
                            // TODO: Add a timeout for the near-flower approach from the close shooting spot.
                            new FollowPath(flowerNearFromClosePath),
                            new InstantCommand(() ->
                                    IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                            new InstantCommand(() ->
                                    FlowerIntakeSubsystem2026.INSTANCE.moveDown())
                    ),
                    enterStage(AutonStage.COLLECT),
                    new Delay(FLOWERY_WAIT_SECONDS)
                )),
                new IfElseCommand(
                        this::hasTimeForFinalCloseShot,
                        new SequentialGroup(
                                enterStage(AutonStage.DRIVE_TO_SHOOT),
                                new InstantCommand(() -> startShooter(TRUST_SHOT_3_CLOSE_RPM)),
                                new ParallelGroup(
                                        new FollowPath(closeShoot3FromFlowerNearPath),
                                        new SequentialGroup(
                                                new Delay(0.5),
                                                new InstantCommand(() ->
                                                        FlowerIntakeSubsystem2026.INSTANCE.moveUp())
                                        )
                                ),
                                settleBeforeShot(0.75),
                                enterStage(AutonStage.SHOOT),
                                shoot(0.8),
                                parkFrom(parkingPath)
                        ),
                        parkFrom(parkingFromFlowerNearPath)
                )
        );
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
                        new FollowPath(approachPath).endAfter(GARDEN_APPROACH_TIMEOUT_SECONDS),
                        new InstantCommand(() ->
                                IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward())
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

    /** Legacy timer-only Trust Partner option, used only when vision mode is disabled. */
    private Command waitForHiveUpOrPartnerTimeout() {
        return HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeout(
                "CLOSE_PARTNER_MANUAL_TIMER", partnerHiveWait, Face.NEAR,
                () -> firstVolleyDoneNanos, () -> partnerDelaySeconds,
                () -> HIVE_UP_SETTLE_SECONDS, () -> false, logging::event);
    }

    /** Use the Play-relative help deadline with only a pending UP streak allowed to finish. */
    private Command waitForPartnerUpOrHelpDeadline() {
        return HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeoutWithUpGrace(
                "CLOSE_PARTNER_AUTO_HELP", partnerHiveWait, Face.NEAR,
                () -> startPressedNanos, () -> PARTNER_HELP_DEADLINE_SECONDS,
                () -> HIVE_UP_SETTLE_SECONDS, () -> true, logging::event);
    }

    private double secondsSinceFirstVolley() {
        return firstVolleyDoneNanos == 0L
                ? 0.0 : (System.nanoTime() - firstVolleyDoneNanos) / 1e9;
    }

    private double secondsSinceStart() {
        return startPressedNanos == 0L
                ? 0.0 : (System.nanoTime() - startPressedNanos) / 1e9;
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

        if (!USE_HIVE_VISION_WAIT) {
            if (gamepad1.dpad_up) {
                helpShootFar = true;
            } else if (gamepad1.dpad_down) {
                helpShootFar = false;
            }
        }

        boolean dpadLeft = gamepad1.dpad_left;
        boolean dpadRight = gamepad1.dpad_right;
        if (!USE_HIVE_VISION_WAIT && dpadLeft && !previousDpadLeft) {
            partnerDelaySeconds = Math.max(
                    0.0, partnerDelaySeconds - PARTNER_DELAY_STEP_SECONDS);
        }
        if (!USE_HIVE_VISION_WAIT && dpadRight && !previousDpadRight) {
            partnerDelaySeconds = Math.min(
                    MAX_PARTNER_DELAY_SECONDS,
                    partnerDelaySeconds + PARTNER_DELAY_STEP_SECONDS);
        }
        previousDpadLeft = dpadLeft;
        previousDpadRight = dpadRight;

        LEDControlSubsystem2026.INSTANCE.updateAutonomousInit(GlobalRobotData.allianceSide,
                HiveVisionSubsystem2026.INSTANCE.isCameraCommunicating());
        telemetry.clearAll();
        telemetry.addData("<b>Alliance (X = BLUE, B = RED)</b>", GlobalRobotData.allianceSide);
        telemetry.addLine("");
        telemetry.addLine("<i>Hello Pickle of the robot</i>");
        telemetry.addLine("<i>This is an Mr. Todone Speaking,</i>");
        telemetry.addLine("----------------------------------------------");
        telemetry.addLine(GlobalRobotData.allianceSide == GlobalRobotData.COLOR.BLUE
                ? "<b><font color='blue'>Favorite fruit: Blueberries!!! (Blue)</font></b>"
                : "<b><font color='red'>Favorite fruit: Raspberries!!! (Red)</font></b>");
        telemetry.addLine("");
        boolean vision = autonStarted ? useVisionPlan : USE_HIVE_VISION_WAIT;
        if (vision) {
            telemetry.addData("Plan", "AUTO: CLOSE UP -> shoot CLOSE; deadline -> help FAR then park");
            telemetry.addData("Help FAR deadline", "%.1f sec after Play", PARTNER_HELP_DEADLINE_SECONDS);
        } else {
            telemetry.addData("Plan", helpShootFar
                    ? "HELP FAR (dpad UP; DOWN = Trust Partner)" : "TRUST PARTNER (dpad DOWN; UP = Help Far)");
            telemetry.addData("Partner delay (dpad L/R)", "%.0f sec after preloads", partnerDelaySeconds);
        }
        telemetry.addLine("");

        HiveVisionSubsystem2026.INSTANCE.addTelemetry(telemetry);
        TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);
        Pose pose = PedroComponent.follower().getPose();
        updateTurretAim(pose);
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        addStageTelemetry();
        telemetry.addData("Minimum spin-up wait", "%.2f sec", SHOOTER_SPINUP_SECONDS);
        telemetry.addData("Fixed preload RPM", "%.0f", SHOT_1_PRELOAD_RPM);
        telemetry.addData("Fixed HELP RPMs: shots 2 / 3", "%.0f / %.0f",
                HELP_SHOT_2_FAR_RPM, HELP_SHOT_3_CLOSE_RPM);
        telemetry.addData("Fixed TRUST RPMs: shots 2 / 3", "%.0f / %.0f",
                TRUST_SHOT_2_CLOSE_RPM, TRUST_SHOT_3_CLOSE_RPM);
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
        useVisionPlan = USE_HIVE_VISION_WAIT;
        autonStarted = true;
        loggedHiveStateChanges = -1;
        startPressedNanos = System.nanoTime();
        new SequentialGroup(
                new WaitUntil(TurretSubsystem2026.INSTANCE::canShoot),
                autonomousSequence()
        ).schedule();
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
                (useVisionPlan ? "AUTO_VISION_HELP" : helpShootFar ? "HELP_FAR" : "TRUST_PARTNER")
                        + ";partner_delay_s=" + partnerDelaySeconds + ";help_deadline_s=" + PARTNER_HELP_DEADLINE_SECONDS,
                shooterRpm.getMode(USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose));
        logHiveStateChange();
        logging.addTelemetry(telemetry);
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        HiveVisionSubsystem2026.INSTANCE.addTelemetry(telemetry);

        addStageTelemetry();
        telemetry.addData("Time since Start", "%.1f sec", secondsSinceStart());
        if (partnerHiveWait.getResult() != HiveUpWait2026.Result.IDLE) {
            telemetry.addData("Hive wait result / observation", "%s / %s",
                    partnerHiveWait.getResult(), partnerHiveWait.getLastObservation());
            telemetry.addData("Hive confirmed UP / settle", "%.2f / %.2f s",
                    partnerHiveWait.getContinuousUpSeconds(), HIVE_UP_SETTLE_SECONDS);
        }
        if (useVisionPlan) {
            telemetry.addData("Help deadline remaining", "%.1f sec",
                    Math.max(0.0, PARTNER_HELP_DEADLINE_SECONDS - secondsSinceStart()));
        } else if (!helpShootFar && firstVolleyDoneNanos != 0L) {
            telemetry.addData(
                    "Partner wait remaining",
                    "%.1f sec",
                    Math.max(0.0, partnerDelaySeconds - secondsSinceFirstVolley())
            );
        }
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
        if (partnerHiveWait.isWaiting()) {
            partnerHiveWait.cancel(System.nanoTime());
            logging.event("HIVE_WAIT_CANCELLED", partnerHiveWait.describe());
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

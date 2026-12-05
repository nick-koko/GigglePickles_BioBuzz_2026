package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.util.AutonomousHandoff2026;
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
 * Minimal red-side autonomous scaffold for the current 2026 robot.
 *
 * <p>The generated Pedro poses and paths stay in this file. Replace the
 * clearly marked placeholder sections with output from the path visualizer.</p>
 */
@Disabled
@Configurable
@Autonomous(name = "Start Close Alone Shooting ", group = "Comp")
public class CloseShootingAlone extends NextFTCOpMode {
    private final AutonomousHandoff2026 autonHandoff = new AutonomousHandoff2026();

    // False preserves the tested fixed targets. True follows TeleOp's live regression/targets.
    public static boolean USE_DISTANCE_BASED_RPM = false;
    // Shared TeleOp RPM/feed map takes priority over regression; independent of ShotTable.ENABLED.
    public static boolean USE_SHOT_MAP = false;
    // Hold this opmode's preload RPM through spin-up and the first volley, even in regression mode.
    public static boolean USE_FIRST_SHOT_LOW_RPM_OVERRIDE = true;

    // Independent fixed RPMs for this opmode, numbered by volley (including preloads).
    // Used when map/regression is off, and as each volley's fixed fallback.
    public static double SHOT_1_PRELOAD_RPM = 2941.0;
    public static double SHOT_2_FAR_RPM = 2945.0;
    public static double SHOT_3_FAR_RPM = 2945.0;
    public static double SHOT_4_FAR_RPM = 2945.0;
    public static double SHOT_4_CLOSE_RPM = 2933.0;
    // Optional minimum wait from shooter start, alongside RPM readiness.
    public static double SHOOTER_SPINUP_SECONDS = 0.0;
    public static double FLOWERY_WAIT_SECONDS = 1.0;
    // Maximum time for the full garden approach; the collection wait still follows.
    public static double GARDEN_APPROACH_TIMEOUT_SECONDS = 3.5;
    public static double GARDEN_SLOW_START = 0.75;
    public static double GARDEN_SLOW_POWER = 0.40;

    // -------------------------------------------------------------------------
    // PEDRO VISUALIZER POSES: paste the Pedro 3 PoseFactory declarations here.
    // The temporary compatibility helper below converts degrees for Pedro 2.
    // -------------------------------------------------------------------------
    //TODO TODO TODO
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.178, 7.7849, 90);
    private final Pose closeShoot1 = poseFactory.of(54.178, 11, 86);
    private final Pose flowerNear = poseFactory.of(14, 45.633, 180);
    private final Pose flowerNearControl1 = poseFactory.of(48.1286, 20.3037, 0);
    private final Pose flowerNearControl2 = poseFactory.of(36.8512, 49.0427, 0);
    private final Pose flowerNearSegment1Start = poseFactory.of(14, 45.633, 86);
    private final Pose flowerNearSegment1End = poseFactory.of(14, 45.633, 100);
    private final Pose flowerNearSegment2Start = poseFactory.of(14, 45.633, 100);
    private final Pose flowerNearSegment2End = poseFactory.of(14, 45.633, 180);
    private final Pose flowerNearSegment3Heading = poseFactory.of(14, 45.633, 180);
    private final Pose farShooting = poseFactory.of(35, 120, 305);
    private final Pose farShootingSegment1Start = poseFactory.of(35, 120, 180);
    private final Pose farShootingSegment1End = poseFactory.of(35, 120, 270);
    private final Pose farShootingSegment2Start = poseFactory.of(35, 120, 270);
    private final Pose farShootingSegment2End = poseFactory.of(35, 120, 305);
    private final Pose flowerfar = poseFactory.of(45.716, 128.8, 90);
    private final Pose flowerfarControl1 = poseFactory.of(46.8042, 101.17, 0);
    private final Pose flowerfarSegment1Start = poseFactory.of(45.716, 128.8, 305);
    private final Pose flowerfarSegment1End = poseFactory.of(45.716, 128.8, 90);
    private final Pose flowerfarSegment2Start = poseFactory.of(45.716, 128.8, 90);
    private final Pose flowerfarSegment2End = poseFactory.of(45.716, 128.8, 90);
    private final Pose farshooting2 = poseFactory.of(35, 120, -55);
    private final Pose farshooting2Control1 = poseFactory.of(43.4511, 114.4166, 0);
    private final Pose farshooting2Segment1Heading = poseFactory.of(35, 120, 90);
    private final Pose farshooting2Segment2Start = poseFactory.of(35, 120, 90);
    private final Pose farshooting2Segment2End = poseFactory.of(35, 120, 305);
    private final Pose gardenintake = poseFactory.of(8, 6.0, 180);
    private final Pose gardenintakeControl1 = poseFactory.of(0, 66.6066, 0);
    private final Pose gardenintakeControl2 = poseFactory.of(75.8361, 26.8206, 0);
    private final Pose gardenintakeSegment1Start = poseFactory.of(8, 6.0, 305);
    private final Pose gardenintakeSegment1End = poseFactory.of(8, 6.0, 270);
    private final Pose gardenintakeSegment2Start = poseFactory.of(8, 6.0, 270);
    private final Pose gardenintakeSegment2End = poseFactory.of(8, 6.0, 220);
    private final Pose gardenintakeSegment3Start = poseFactory.of(8, 6.0, 220);
    private final Pose gardenintakeSegment3End = poseFactory.of(8, 6.0, 220);
    private final Pose gardenintakeSegment4Start = poseFactory.of(8, 6.0, 220);
    private final Pose gardenintakeSegment4End = poseFactory.of(8, 6.0, 180);
    private final Pose closeShoot2Start = poseFactory.of(8, 6.0, 180);
    private final Pose closeShoot2 = poseFactory.of(42.924, 14.3419, 67);
    private final Pose parkingStart = poseFactory.of(42.924, 14.3419, 67);
    private final Pose parking = poseFactory.of(13, 95.3931, 0);
    private final Pose parkingControl1 = poseFactory.of(8.1788, 74.5683, 0);
    private final Pose parkingFarStart = poseFactory.of(35, 120, 305);
    private final Pose parkingFarControl1 = poseFactory.of(36.0595, 92.6635, 0);

    public Path closeShoot1() {
        return line(start, closeShoot1).linear(start, closeShoot1);
    }

    public Path flowerNear() {
        return curve(closeShoot1, flowerNearControl1, flowerNearControl2, flowerNear).heading(Interpolator.piecewise().until(0.2095, Interpolator.linear(flowerNearSegment1Start, flowerNearSegment1End)).until(0.7896, Interpolator.linear(flowerNearSegment2Start, flowerNearSegment2End)).until(1, Interpolator.constant(flowerNearSegment3Heading)));
    }

    public Path farShooting() {
        return line(flowerNear, farShooting).heading(Interpolator.piecewise().until(0.184, Interpolator.linear(farShootingSegment1Start, farShootingSegment1End)).until(1, Interpolator.linear(farShootingSegment2Start, farShootingSegment2End)));
    }

    public Path flowerfar() {
        return curve(farShooting, flowerfarControl1, flowerfar).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(flowerfarSegment1Start, flowerfarSegment1End)).until(1, Interpolator.linear(flowerfarSegment2Start, flowerfarSegment2End)));
    }

    public Path farshooting2() {
        return curve(flowerfar, farshooting2Control1, farshooting2).heading(Interpolator.piecewise().until(0.1646, Interpolator.constant(farshooting2Segment1Heading)).until(1, Interpolator.linear(farshooting2Segment2Start, farshooting2Segment2End)));
    }

    public Path gardenintake() {
        return curve(farshooting2, gardenintakeControl1, gardenintakeControl2, gardenintake).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(gardenintakeSegment1Start, gardenintakeSegment1End)).until(0.75, Interpolator.linear(gardenintakeSegment2Start, gardenintakeSegment2End)).until(0.875, Interpolator.linear(gardenintakeSegment3Start, gardenintakeSegment3End)).until(1, Interpolator.linear(gardenintakeSegment4Start, gardenintakeSegment4End)));
    }

    public Path closeShoot2() {
        return line(closeShoot2Start, closeShoot2).linear(closeShoot2Start, closeShoot2);
    }

    public Path farshooting3() {
        return curve(closeShoot2Start, farshooting2Control1, farshooting2).heading(Interpolator.piecewise().until(0.1646, Interpolator.constant(farshooting2Segment1Heading)).until(1, Interpolator.linear(farshooting2Segment2Start, farshooting2Segment2End)));
    }
    public Path parking() {
        return curve(parkingStart, parkingControl1, parking).linear(parkingStart, parking);
    }

    public Path parkingFromFar() {
        return curve(parkingFarStart, parkingFarControl1, parking).linear(parkingFarStart, parking);
    }

//todo todo
    // -------------------------------------------------------------------------
    // PEDRO VISUALIZER PATH FIELDS: add generated Path/PathChain fields here.
    // -------------------------------------------------------------------------
    private PathChain closeshootPath;
    private PathChain flowerNearPath;
    private PathChain farShootingPath;
    private PathChain parkingPath;
    private PathChain farshooting2Path;
    private PathChain farshooting3Path;
    private PathChain flowerfarPath;
    private PathChain gardenintakePath;
    private PathChain closeshoot2Path;
    private PathChain parkingFarPath;


    private boolean autonStarted;
    private int loggedHiveStateChanges;
    // Selected during init: dpad up = far, dpad down = close.
    private boolean shootGardenBallsFromFar;
    private enum AutonStage {
        READY,
        SPIN_UP,
        SHOOT_PRELOADS,
        DRIVE_TO_FLOWER,
        COLLECT,
        DRIVE_TO_SHOOT,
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

    public CloseShootingAlone() {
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
        AutonomousShooterRpm2026.validateFixedTargets(SHOT_1_PRELOAD_RPM, SHOT_2_FAR_RPM, SHOT_3_FAR_RPM, SHOT_4_FAR_RPM, SHOT_4_CLOSE_RPM);
        AutonomousShooterRpm2026.validateConfiguration(USE_SHOT_MAP);
        logging.registerConfigurationClass(ShotTable.class);
        HiveVisionSubsystem2026.INSTANCE.setRobotYSupplier(() -> PedroComponent.follower().getPose().getY());
        AutonomousShooterStartup2026.validateConfiguration(SHOOTER_SPINUP_SECONDS);
        startupReady.reset();
        logging.registerConfigurationClass(AutonomousShooterStartup2026.class);
        shooterRpm.reset(SHOT_1_PRELOAD_RPM, USE_FIRST_SHOT_LOW_RPM_OVERRIDE);
        TurretSubsystem2026.INSTANCE.prepareAutonomous();
        autonStarted = false;
        shootGardenBallsFromFar = false;
        autonStage = AutonStage.READY;
        stageStartNanos = 0L;
        LEDControlSubsystem2026.INSTANCE.clearStagePulse();
        GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;

        // Clear any handoff left from an earlier run. This autonomous publishes
        // a fresh final pose only after Play has actually been pressed.
        GlobalRobotData.hasAutonRun = false;
        GlobalRobotData.endAutonPose = null;
        GlobalRobotData.endAutonBallCount = -1;

        ShooterSubsystem2026.INSTANCE.stop();
        IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        FlowerIntakeSubsystem2026.INSTANCE.moveUp();
        shotSequence.reset();

        PedroComponent.follower().setStartingPose(start);
        buildPaths();
    }

    /**
     * Build paths in this file instead of maintaining a separate season path
     * class. Translate Pedro 3 visualizer output into the Pedro 2 pathBuilder
     * syntax shown here.
     */
    //TODO TODO TODO
    private void buildPaths() {
        // ---------------------------------------------------------------------
        // BEGIN PEDRO VISUALIZER BUILD-PATHS PASTE SECTION
        //
        // Add one addPath(...) call for each pasted visualizer path method.
        // ---------------------------------------------------------------------
        closeshootPath = PedroComponent.follower().pathBuilder()
                .addPath(closeShoot1())
                .build();

        flowerNearPath = PedroComponent.follower().pathBuilder()
                .addPath(flowerNear())
                .build();

        farShootingPath = PedroComponent.follower().pathBuilder()
                .addPath(farShooting())
                .build();

        flowerfarPath  = PedroComponent.follower().pathBuilder()
                .addPath(flowerfar())
                .build();

        farshooting2Path  = PedroComponent.follower().pathBuilder()
                .addPath(farshooting2())
                .build();

        gardenintakePath = PedroComponent.follower().pathBuilder()
                .addPath(gardenintake())
                .addParametricCallback(GARDEN_SLOW_START, () ->
                        PedroComponent.follower().setMaxPowerScaling(GARDEN_SLOW_POWER))
                .build();

        closeshoot2Path = PedroComponent.follower().pathBuilder()
                .addPath(closeShoot2())
                .build();

        farshooting3Path  = PedroComponent.follower().pathBuilder()
                .addPath(farshooting3())
                .build();

        parkingPath = PedroComponent.follower().pathBuilder()
                .addPath(parking())
                .build();

        parkingFarPath = PedroComponent.follower().pathBuilder()
                .addPath(parkingFromFar())
                .build();
        // END PEDRO VISUALIZER BUILD-PATHS PASTE SECTION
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

    /**
     * This is the section to expand when the visualizer produces multiple path
     * chains or when mechanism commands need to run between paths.
     */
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

    private Command pathFollowingShootClose1() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(closeshootPath);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }
    private Command pathFollowingToFlowerNear() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(flowerNearPath);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }
    private Command pathFollowingCommandToFarShooting() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(farShootingPath);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }
    private Command pathFollowingToParkFromClose() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(parkingPath);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }

    private Command pathFollowingToParkFromFar() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(parkingFarPath);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }

    private Command pathFollowingToFlowerFar() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(flowerfarPath);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }

    private Command pathFollowingToShootingFar2() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(farshooting2Path);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }

    private Command pathFollowingToGardenIntake() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(gardenintakePath);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }

    private Command pathFollowingCloseShoot2() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(closeshoot2Path);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }

    private Command pathFollowingToShootingFar3() {
        // ---------------------------------------------------------------------
        // BEGIN PATH-FOLLOWING SEQUENCE SECTION
        //
        // For one generated PathChain, the default return is sufficient.
        // For multiple paths, return a SequentialGroup of FollowPath commands.
        // ---------------------------------------------------------------------

        return new FollowPath(farshooting3Path);
        // END PATH-FOLLOWING SEQUENCE SECTION
    }



    //TODO TODO TODO
    private Command autonomousSequence() {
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
                pathFollowingShootClose1().endAfter(1.0),
                waitForOpeningShooter(),
                enterStage(AutonStage.SHOOT_PRELOADS),
                shoot(0.8, shooterRpm::finishFirstVolley),
                enterStage(AutonStage.DRIVE_TO_FLOWER),
                collectUntilFull(new SequentialGroup(
                    new ParallelGroup(
                        // TODO: Add a timeout for this near-flower approach.
                        pathFollowingToFlowerNear(),
                        new InstantCommand(() ->
                            IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                        new InstantCommand(() ->
                            FlowerIntakeSubsystem2026.INSTANCE.moveDown())
                    ),
                    enterStage(AutonStage.COLLECT),
                    new Delay( FLOWERY_WAIT_SECONDS)
                )),
                new InstantCommand(() ->
                        startShooter(
                                SHOT_2_FAR_RPM
                        )
                ),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new ParallelGroup(
                    pathFollowingCommandToFarShooting(),
                    new SequentialGroup(
                            new Delay(0.5),
                            new InstantCommand(() ->
                                    FlowerIntakeSubsystem2026.INSTANCE.moveUp())
                    )
                ),
                enterStage(AutonStage.SHOOT),
                shoot(0.8),

                enterStage(AutonStage.DRIVE_TO_FLOWER),
                collectUntilFull(new SequentialGroup(
                    new ParallelGroup(
                            pathFollowingToFlowerFar().endAfter(2.5),
                            new InstantCommand(() ->
                                    IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward()),
                            new InstantCommand(() ->
                                    FlowerIntakeSubsystem2026.INSTANCE.moveDown())
                    ),
                    enterStage(AutonStage.COLLECT),
                    new Delay( FLOWERY_WAIT_SECONDS)
                )),
                enterStage(AutonStage.DRIVE_TO_SHOOT),
                new InstantCommand(() -> startShooter(SHOT_3_FAR_RPM)),
                new ParallelGroup(
                        pathFollowingToShootingFar2(),
                        new SequentialGroup(
                                new Delay(0.5),
                                new InstantCommand(() ->
                                    FlowerIntakeSubsystem2026.INSTANCE.moveUp())
                        )
                ),
                //new Delay(0.50),
                new Delay(0.75),
                enterStage(AutonStage.SHOOT),
                shoot(0.8),

                collectUntilFull(new SequentialGroup(
                    new ParallelGroup(
                            // Advance even if a nectar ball blocks the corner. The follower
                            // may keep trying during the collection wait until the next path.
                            pathFollowingToGardenIntake().endAfter(GARDEN_APPROACH_TIMEOUT_SECONDS),
                            new InstantCommand(() ->
                                IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward())
                    ),
                    new Delay(2.0)
                )),
                new InstantCommand(() -> startShooter(shootGardenBallsFromFar
                        ? SHOT_4_FAR_RPM : SHOT_4_CLOSE_RPM)),
                shootGardenBallsFromFar
                        ? pathFollowingToShootingFar3()
                        : pathFollowingCloseShoot2(),
                new Delay(0.75),
                enterStage(AutonStage.SHOOT),
                shoot(0.8),

                enterStage(AutonStage.PARK),
                shootGardenBallsFromFar
                        ? pathFollowingToParkFromFar()
                        : pathFollowingToParkFromClose(),
                new WaitUntil(() -> !shotSequence.isActive()),
                new InstantCommand(() ->
                    ShooterSubsystem2026.INSTANCE.stop()),
                new InstantCommand(() ->
                        IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake()),
                enterStage(AutonStage.DONE)
        );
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
        return autonomousShots.shoot(departureDelayFromFeedStartSeconds);
    }

    private Command shoot(double departureDelayFromFeedStartSeconds, Runnable afterFeed) {
        return autonomousShots.shoot(departureDelayFromFeedStartSeconds, afterFeed);
    }

    private void startShooter(double fixedRpm) {
        shooterRpm.start(fixedRpm, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, PedroComponent.follower().getPose());
    }

    private Command enterStage(AutonStage stage) {
        return new InstantCommand(() -> {
            // This indicates command progression, not verified physical arrival.
            autonStage = stage;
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
        if (gamepad1.x) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.BLUE;
        } else if (gamepad1.b) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;
        }
        if (gamepad1.dpad_up) {
            shootGardenBallsFromFar = true;
        } else if (gamepad1.dpad_down) {
            shootGardenBallsFromFar = false;
        }

        telemetry.addData("Alliance (X = BLUE, B = RED)", GlobalRobotData.allianceSide);
        HiveVisionSubsystem2026.INSTANCE.addTelemetry(telemetry);
        TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);
        Pose pose = PedroComponent.follower().getPose();
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        addStageTelemetry();
        telemetry.addData(
                "Garden balls shot from",
                shootGardenBallsFromFar
                        ? "FAR (dpad up) -> park from far"
                        : "CLOSE (dpad down) -> park from close"
        );

        telemetry.addLine("Hello Pickle of the robot");
        telemetry.addLine("This is an Mr. Todone Speaking,");
        telemetry.addLine("----------------------------------------------");
        telemetry.addLine(
                GlobalRobotData.allianceSide == GlobalRobotData.COLOR.BLUE
                        ? "Favorite fruit: Blueberries!!! (Blue)"
                        : "Favorite fruit: Raspberries!!! (Red)"
        );
        telemetry.addData("Fixed RPMs: shots 1 / 2 / 3", "%.0f / %.0f / %.0f",
                SHOT_1_PRELOAD_RPM, SHOT_2_FAR_RPM, SHOT_3_FAR_RPM);
        telemetry.addData("Fixed RPMs: shot 4 FAR / CLOSE", "%.0f / %.0f",
                SHOT_4_FAR_RPM, SHOT_4_CLOSE_RPM);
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
        autonStarted = true;
        loggedHiveStateChanges = -1;
        new SequentialGroup(
                new WaitUntil(TurretSubsystem2026.INSTANCE::canShoot),
                autonomousSequence()
        ).schedule();
    }

    @Override
    public void onUpdate() {
        TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);
        // The shared controller owns feed timing and the timed shooter boost.
        Pose pose = PedroComponent.follower().getPose();
        autonHandoff.capture(pose, IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount(),
                TurretSubsystem2026.INSTANCE.getLoggingController().snapshot());
        shooterRpm.update(USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        ShooterSubsystem2026 shooter = ShooterSubsystem2026.INSTANCE;
        startupReady.update(System.nanoTime(), shooter.getControlSampleNanos(),
                shooter.getMeasuredFlywheelRpm(), shooter.getTargetFlywheelRpm(), shooter.isEnabled());
        shotSequence.update();
        autonomousShots.update();
        telemetry.addData("Opening shooter readiness", startupReady.getResult());
        logging.update(pose, PedroComponent.follower(), autonStage.name(),
                shootGardenBallsFromFar ? "GARDEN_SHOT_FAR" : "GARDEN_SHOT_CLOSE",
                shooterRpm.getMode(USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose));
        logHiveStateChange();
        logging.addTelemetry(telemetry);
        shooterRpm.addTelemetry(telemetry, USE_DISTANCE_BASED_RPM, USE_SHOT_MAP, pose);
        HiveVisionSubsystem2026.INSTANCE.addTelemetry(telemetry);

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
        if (autonStarted) {
            autonHandoff.publish();
            logging.event("AUTON_HANDOFF", autonHandoff.describe());
        }
        logging.stop();
        autonomousShots.cancel();
        ShooterSubsystem2026.INSTANCE.stop();
        IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake();
        LEDControlSubsystem2026.INSTANCE.clearStagePulse();


        TurretSubsystem2026.INSTANCE.stop();
        HiveVisionSubsystem2026.INSTANCE.stop();
        super.onStop();
    }
}

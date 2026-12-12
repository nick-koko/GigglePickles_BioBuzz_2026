package org.firstinspires.ftc.teamcode.pedroPathing;

import android.os.Environment;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.logging.RobotLogging2026;
import org.firstinspires.ftc.teamcode.logging.ShotTuningRecorder2026;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.IntakeWithSensorsSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.LEDControlSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.ShotSequenceController2026;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotCalibrationTable2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026;
import org.firstinspires.ftc.teamcode.util.HeadingTurnController2026;

import java.util.Vector;
import java.util.Locale;
import java.io.File;

import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Minimal driver-controlled OpMode for the 2026 BioBuzz robot.
 *
 * <p>This records alliance and accepts an autonomous pose handoff, but
 * intentionally has no alliance-specific driving, camera, or 2025
 * three-ball state-machine dependencies.</p>
 */
@Configurable
@TeleOp(name = "Pickles 2026 Minimal Teleop", group = "Comp")
public class Pickles2026Teleop extends NextFTCOpMode {
    public static double START_X_INCHES = 54.178; // Solo autonomous start; standalone practice placement.
    public static double START_Y_INCHES = 8.75;
    public static double START_HEADING_DEGREES = 270.0;

    public static double DRIVE_POWER = 1.0;
    public static double TURN_POWER = 0.45;
    public static double SHOOTER_FALLBACK_RPM = 3175.0;
    public static double SHOOTER_RPM_STEP = 25.0;
    // GP2 D-pad adjusts this additive trim in either regression or table mode.
    public static double SHOOTER_RPM_TRIM = 0.0;
    // Legacy RPM/Y-offset calibration. The unified ShotTable takes precedence when populated/enabled.
    public static boolean USE_SHOT_TABLE = false;
    public static double REGRESSION_RPM_PER_INCH = 16.45; //16.5? -> Change to if we start missing low.
    public static double REGRESSION_RPM_INTERCEPT = 2160; //2415
    // Shows only the values needed while tuning shots on the Driver Station.
    public static boolean SHOT_TUNING_TELEMETRY_ONLY = false;

    // Field coordinates in Pedro inches. These reference values are independent
    // of the aim points so that tuning aim does not alter the RPM regression.
    public static double FLOWER_CENTER_X = 60.0;
    public static double FLOWER_CENTER_Y = 72.0;

    // Robot position thresholds for choosing the aim point.
    public static double SHOOT_TARGET_X_SPLIT = 60.0;
    public static double SHOOT_TARGET_Y_SPLIT = 72.0;

    // Aim points, independently adjustable in Panels.
    public static double SHOOT_TARGET_X = 59.5;
    public static double SHOOT_TARGET_X_AFTER = 53;
    public static double SHOOT_TARGET_Y = 60.0;
    public static double SHOOT_TARGET_Y_ABOVE_SPLIT = 84.0;

    // Preserve the distance reference used by the existing RPM regression.
    public static double RPM_REFERENCE_Y_BELOW = 60.0;
    public static double RPM_REFERENCE_Y_ABOVE = 84.0;

    // TODO: enter the measured limits. Zero disables that bound; units are inches
    // from the robot's Pedro pose to the currently selected shooting target.
    public static double MIN_SHOOT_DISTANCE_INCHES = 30.0;
    public static double MAX_SHOOT_DISTANCE_INCHES = 80.0;
    public static boolean SHOOT_RANGE_WARNINGS_ENABLED = true;
    // Keeps ball-count LEDs visible while collecting. False warns anywhere out of range.
    public static boolean SHOOT_RANGE_WARNING_ONLY_WHILE_AIMING_OR_FIRING = true;
    // TeleOp feeding permission, separate from the tighter white alignment LED.
    public static double SHOOT_AIM_TOLERANCE_DEGREES = 8.0;
    public static boolean ENABLE_SHOOT_RPM_READY_GATE = true;
    public static double SHOOT_RPM_READY_TOLERANCE = 100.0;
    public static double SHOOT_RPM_PREPARATION_TOLERANCE = 150.0;
    public static boolean ENABLE_SHOOT_RPM_HYSTERESIS = true;
    public static double SHOOT_RPM_READY_HOLD_SECONDS = 0.05;
    public static boolean ENABLE_FIRST_BALL_SETTLE = true;
    public static double FIRST_BALL_SETTLE_ERROR_DEGREES = 3.0;
    public static double FIRST_BALL_SETTLE_HOLD_SECONDS = 0.03;
    public static double FIRST_BALL_SETTLE_MAX_SECONDS = 0.12;
    public static double SHOOT_GATE_OPEN_DELAY_SECONDS = 0.05; // TeleOp trial; shared/autonomous default remains 0.10.
    public static boolean HOLD_RPM_DURING_FEED = true;
    public static double SHOOT_RPM_MAX_SAMPLE_AGE_SECONDS = 0.15;
    public static double MAX_SHOOT_TRANSLATION_IPS = 12.0; // Previously 8.0
    public static double MAX_SHOOT_ROTATION_DEGREES_PER_SECOND = 15.0; // Previously 10.0
    public static double SHOOT_MOTION_SETTLE_SECONDS = 0.0; // Previously 0.10; allow the first within-limit sample.
    public static double TURRET_CHASSIS_ASSIST_MARGIN_DEGREES = 5.0;
    public static double LED_AIM_TOLERANCE_DEGREES = 2.0;
    public static double LED_AIM_MAX_YAW_DEGREES_PER_SECOND = 10.0;
    public static double LED_AIM_HOLD_SECONDS = 0.15;

    // false: custom P/D below. true: Pedro heading PIDF gains from Constants.
    public static boolean USE_PEDRO_AIM_PIDF = false;
    public static double AIM_TURN_KP_PER_DEGREE = 0.012;
    // Power per degree/second of measured yaw rate; zero disables damping.
    public static double AIM_TURN_KD_PER_DEGREE_PER_SECOND = 0.001;
    public static double CARDINAL_TURN_KP_PER_DEGREE = 0.009;
    // Applied to either controller: add kS, then enforce the minimum, then cap.
    // Both can be zero. Compensation is omitted during braking/inside tolerance.
    public static double AUTO_TURN_MIN_POWER = 0.0;
    // The old MIN_POWER was additive; this preserves that behavior by default.
    public static double AUTO_TURN_KS = 0.04; //0.052;
    public static double AUTO_TURN_MAX_POWER = 0.60;
    public static double AUTO_TURN_TOLERANCE_DEGREES = 1.0;
    public static double AUTO_TURN_SETTLE_SPEED_DEGREES_PER_SECOND = 5.0;
    public static boolean ENABLE_DPAD_TURNING = false;

    // Historical GP1 D-pad field-heading mapping.
    public static double DPAD_UP_HEADING_DEGREES = 0.0;
    public static double DPAD_LEFT_HEADING_DEGREES = 90.0;
    public static double DPAD_DOWN_HEADING_DEGREES = 180.0;
    public static double DPAD_RIGHT_HEADING_DEGREES = -90.0;

    public static boolean ENABLE_MOVING_SHOT_COMPENSATION = true;

    public static double SHOOTER_LOOKAHEAD_SECONDS = 0.2;
    public static double MAX_MOVING_RPM_COMPENSATION = 120.0;

    private Pose startingPose, resetPose;
    private long teleopAimStartedNanos;
    private GlobalRobotData.AutonomousReference startingAutonomousReference;
    private String startingReferenceInput;
    private boolean selectAllianceSide;
    private boolean startedFromAuton;
    private HeadingTurnController2026 headingTurnController;
    private boolean automaticTurnWasActive;
    private boolean previousUsePedroAimPidf;
    private boolean previousTableSolutionActive;
    private double previousAimTargetX;
    private double previousAimTargetY;
    private double automaticTurnRawPower;
    private long ledAimAlignedSinceNanos;
    private long shootMotionWithinLimitsSinceNanos;
    private final ShotSequenceController2026 shotSequence =
            new ShotSequenceController2026();
    private final RobotLogging2026 logging = new RobotLogging2026();
    private ShotTuningRecorder2026 tuningRecorder;
    private long rpmReadySinceNanos, rpmReadyPreviousSampleNanos;
    private double rpmReadyTarget = Double.NaN;
    private long firstBallSettleSinceNanos, firstBallAlignedSinceNanos;
    private int lastEntryEvidence=-1;
    private boolean lastEntryHistory;
    private boolean rpmReadyForShot;
    private String rpmGateReason = "NOT_CHECKED", shotPermissionReason = "NOT_CHECKED";
    private String startingGateReason = "OTHER_START_GATE";
    private boolean shotRpmHeld;
    private double heldShotRpm = Double.NaN;
    private int heldRpmSequenceId;

    public Pickles2026Teleop() {
        addComponents(
                new PedroComponent(Constants::createFollower),
                new SubsystemComponent(
                        ShooterSubsystem2026.INSTANCE,
                        IntakeWithSensorsSubsystem2026.INSTANCE,
                        LEDControlSubsystem2026.INSTANCE,
                        FlowerIntakeSubsystem2026.INSTANCE,
                        TurretSubsystem2026.INSTANCE
                ),
                BulkReadComponent.INSTANCE
        );
    }

    @Override
    public void onInit() {
        teleopAimStartedNanos=0;
        GlobalRobotData.shotSpotPoseHandoff = null;
        ShotTable.resetTuningOverrides();
        ShotTable.setTuningVolleyActive(false);
        firstBallSettleSinceNanos=firstBallAlignedSinceNanos=0;lastEntryEvidence=-1;
        validateShootingFeedbackSettings();
        ShotTable.validateConfiguration();
        logging.registerConfigurationClass(ShotTable.class);
        logging.registerConfigurationClass(Constants.class);
        logging.registerConfigurationClass(org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.class);
        selectStartingReference();
        // Init only reads/verifies; neither pose nor turret handoff is consumed before Play.
        TurretSubsystem2026.INSTANCE.prepareTeleop(
                startingAutonomousReference == null ? null : startingAutonomousReference.turret);
        LEDControlSubsystem2026.INSTANCE.setShootingFeedback(false, false);
        ledAimAlignedSinceNanos = 0L;
        shootMotionWithinLimitsSinceNanos = 0L;
        resetShotRpmHold();
        resetRpmReadiness();
        IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        ShooterSubsystem2026.INSTANCE.stop();
        shotSequence.reset();
        resetPose = new Pose(8.5, 57.15, Math.toRadians(0));

        if (startingAutonomousReference != null) {
            if (startingAutonomousReference.ballCount >= 0) {
                IntakeWithSensorsSubsystem2026.INSTANCE.setBallCount(
                        startingAutonomousReference.ballCount
                );
            }
        }

        //PedroComponent.follower().setStartingPose(startingPose);
    }

    /** Hardware-free selection, deliberately read-only across repeated Init. */
    private void selectStartingReference() {
        startingReferenceInput = GlobalRobotData.describeAutonomousReference();
        startingAutonomousReference = GlobalRobotData.peekAutonomousReference();
        startedFromAuton = startingAutonomousReference != null;
        startingPose = startedFromAuton ? startingAutonomousReference.pose() : configuredStartingPose();
        selectAllianceSide = !startedFromAuton;
    }

    private String startingReferenceDescription() {
        return "source=" + (startedFromAuton ? "AUTONOMOUS" : "PRACTICE_DEFAULT")
                + " selected_pose=" + startingPose
                + " " + (startingAutonomousReference == null ? "reference=NONE" : startingAutonomousReference.describe())
                + " init_input={" + startingReferenceInput + "}";
    }

    @Override
    public void onWaitForStart() {
        IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
        telemetry.addData("Starting pose source", startedFromAuton ? "AUTONOMOUS HANDOFF" : "PRACTICE DEFAULT");
        double pinpointYawScalar = PedroComponent.follower().getPoseTracker().getLocalizer().getTurningMultiplier();
        telemetry.addData("Pinpoint current yaw scalar", "%.8f", pinpointYawScalar);

        double pinpointYawScalar = PedroComponent.follower().getPoseTracker().getLocalizer().getTurningMultiplier();
        telemetry.addData("What scalar we have", "%.6f", pinpointYawScalar);
        telemetry.addData("What scalar we want", "%.6f", pinpointYawScalar * 0.9971);

        if (selectAllianceSide) {
            if (gamepad1.xWasPressed()) {
                GlobalRobotData.allianceSide = GlobalRobotData.COLOR.BLUE;
            } else if (gamepad1.bWasPressed()) {
                GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;
            }
        }

        if (SHOT_TUNING_TELEMETRY_ONLY || ShotTable.TUNING_MODE) {
            telemetry.addLine("INIT: displayed pose is the selected starting pose");
            telemetry.addData("Alliance (X blue / B red)", GlobalRobotData.allianceSide);
            addShotTuningTelemetry(startingPose, calculateShotSettings(startingPose), 0.0,
                    "WAITING FOR PLAY", false);
            telemetry.update();
            return;
        }

        telemetry.addLine("Hello Pickle of the robot");
        telemetry.addLine("This is an Mr. Todone Speaking,");
        telemetry.addLine("----------------------------------------------");
        if (GlobalRobotData.allianceSide == GlobalRobotData.COLOR.BLUE) {
            telemetry.addLine("Favorite fruit: Blueberries!!! (Blue)");
        } else {
            telemetry.addLine("Favorite fruit: Raspberries!!! (Red)");
        }

        if (selectAllianceSide) {
            telemetry.addLine("Press X for BLUE or B for RED");
        }

        telemetry.addLine("Pickles 2026 ready");
        telemetry.addLine("GP1: left stick drive/strafe, right stick turn");
        if (TurretSubsystem2026.INSTANCE.usesTurretAim()) {
            telemetry.addLine("Turret tracks automatically; hold RT or GP1 LB / GP2 RB for chassis reach assist");
        } else {
            telemetry.addLine("GP1: hold LB to aim chassis at shooting target");
        }
        telemetry.addLine("GP1 D-pad: face absolute 0/90/180/-90 headings");
        telemetry.addLine("GP2 D-pad up/down: trim calculated shooter RPM");
        telemetry.addLine("GP1/GP2: A intake/re-arm, hold B intake-only outtake, X stop; GP2 LT full-speed intake-only reverse");
        telemetry.addLine("Shooter runs throughout TeleOp; hold RT for shooting / reach assist");
        telemetry.addLine("GP2: LB toggles flower intake up/down");
        telemetry.addData("Starting pose source", startedFromAuton ? "AUTON" : "DEFAULT");
        telemetry.addData(
                "Starting pose",
                "(%.1f, %.1f, %.1f deg)",
                startingPose.getX(),
                startingPose.getY(),
                Math.toDegrees(startingPose.getHeading())
        );
        telemetry.addData("Tracked balls", intake.getBallCount());
        telemetry.addData(
                "Ball sensors",
                "shooter %s | middle-high %s | middle-low %s | entry %s",
                beamState(intake.isBallAtShooterBeamBroken()),
                beamState(intake.isMiddleHighBeamBroken()),
                beamState(intake.isMiddleLowBeamBroken()),
                beamState(intake.isIntakeEntryBeamBroken())
        );
        telemetry.addData("Shooter gate", "%.3f", intake.getGatePosition());
        telemetry.addData("Shot RPM selection", ShotTable.ENABLED ? "SHOT MAP (existing settings if empty)"
                : USE_SHOT_TABLE ? "LEGACY TABLE (regression if empty)" : "REGRESSION");
        TurretSubsystem2026.INSTANCE.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        teleopAimStartedNanos=System.nanoTime();
        logging.start(getClass().getSimpleName(), "TELEOP", shotSequence, true);
        tuningRecorder = ShotTuningRecorder2026.newSession(
                new File(Environment.getExternalStorageDirectory(), "FIRST/shot_tuning2026"));
        tuningRecorder.resetCaptureInputs(gamepad2.y, ShotTable.CAPTURE_REQUEST_ID);
        TurretSubsystem2026.INSTANCE.startTeleop();
        IntakeWithSensorsSubsystem2026.INSTANCE.setPreopenGateWhenFull(PREOPEN_GATE_WHEN_FULL);
        PedroComponent.follower().setStartingPose(startingPose);
        PedroComponent.follower().startTeleopDrive();
        boolean consumed = GlobalRobotData.consumeAutonomousReference(startingAutonomousReference);
        logging.event("TELEOP_POSE_HANDOFF", startingReferenceDescription() + " consumed=" + consumed
                + " applied_pose=" + PedroComponent.follower().getPose());
        headingTurnController = new HeadingTurnController2026(
                PedroComponent.follower().getConstants()
        );
        automaticTurnWasActive = false;
        shootMotionWithinLimitsSinceNanos = 0L;
        resetShotRpmHold();
        resetRpmReadiness();
        FlowerIntakeSubsystem2026.INSTANCE.moveUp();
        IntakeWithSensorsSubsystem2026.INSTANCE.intakeForward();
        ShooterSubsystem2026.INSTANCE.spinUp(calculateShotSettings(startingPose).rpm);
        ShooterSubsystem2026.INSTANCE.setRecoveryAssistAllowed(true);
        shotSequence.reset();
    }

    public static boolean PREOPEN_GATE_WHEN_FULL = true;

    @Override
    public void onUpdate() {
        IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
        intake.setPreopenGateWhenFull(PREOPEN_GATE_WHEN_FULL);
        ShooterSubsystem2026 shooter = ShooterSubsystem2026.INSTANCE;
        FlowerIntakeSubsystem2026 flower = FlowerIntakeSubsystem2026.INSTANCE;
        LEDControlSubsystem2026 leds = LEDControlSubsystem2026.INSTANCE;
        TurretSubsystem2026 turret = TurretSubsystem2026.INSTANCE;

        if (!ShotTable.TUNING_MODE && gamepad2.dpadUpWasPressed()) {
            SHOOTER_RPM_TRIM += Math.abs(SHOOTER_RPM_STEP);
        }
        if (!ShotTable.TUNING_MODE && gamepad2.dpadDownWasPressed()) {
            SHOOTER_RPM_TRIM -= Math.abs(SHOOTER_RPM_STEP);
        }
        if (gamepad2.left_bumper) {
            flower.moveDown();
        }
        else {
            flower.moveUp();
        }
        if (gamepad2.backWasPressed()) {
            PedroComponent.follower().setPose(resetPose);
        }
        double drive = -gamepad1.left_stick_y * DRIVE_POWER;
        double strafe = -gamepad1.left_stick_x * DRIVE_POWER;
        double turn = -gamepad1.right_stick_x * TURN_POWER;

        Pose pose = PedroComponent.follower().getPose();
        double angularVelocityRadiansPerSecond =
                PedroComponent.follower().getPoseTracker().getAngularVelocity();
        ShotTable.setTuningVolleyActive(shotSequence.isActive());
        ShotSettings shot = calculateShotSettings(pose,teleopAimElapsedSeconds());
        double targetX = shot.aimX;
        double targetY = shot.aimY;
        double targetDx = targetX - TurretSubsystem2026.pivotFieldX(pose.getX(),pose.getHeading());
        double targetDy = targetY - TurretSubsystem2026.pivotFieldY(pose.getY(),pose.getHeading());
        // Range warnings and regression use distance to the nominal physical target,
        // not the calibrated aim point (which may intentionally be above/beside it).
        double targetDistanceInches = shot.distanceInches;
        double targetHeadingRadians = Math.atan2(targetDy, targetDx);

        String turnMode = "MANUAL";
        double commandedHeadingRadians = Double.NaN;
        double headingErrorRadians = 0.0;
        automaticTurnRawPower = 0.0;

        // Aim intent requests chassis assistance and range feedback. The flywheel
        // runs independently throughout active TeleOp.
        boolean aimRequested = gamepad1.left_bumper || gamepad2.right_bumper;
        boolean trackingTurret = turret.usesTurretAim();
        boolean firingRequested = shotSequence.isTriggerPressed(gamepad1.right_trigger, gamepad2.right_trigger);
        boolean fullSpeedIntakeReverse = shotSequence.isTriggerPressed(0,gamepad2.left_trigger);
        boolean chassisAimActive = chassisAimRequested(trackingTurret, aimRequested, firingRequested,
                gamepad1.x || gamepad2.x, fullSpeedIntakeReverse || gamepad1.b || gamepad2.b || intake.isJamReversing());
        if (trackingTurret) {
            //turret.aimAt(targetX, targetY, pose.getX(), pose.getY(), pose.getHeading());
            turret.aimAtPredictive(
                    targetX,
                    targetY,
                    pose.getX(),
                    pose.getY(),
                    pose.getHeading(),
                    PedroComponent.follower().getVelocity().getXComponent(),
                    PedroComponent.follower().getVelocity().getYComponent(),
                    angularVelocityRadiansPerSecond
            );
            turnMode = "TURRET TARGET / MANUAL CHASSIS";
        }
        if (chassisAimActive) {
            if (!automaticTurnWasActive || previousUsePedroAimPidf != USE_PEDRO_AIM_PIDF
                    || shot.nominalX != previousAimTargetX || shot.nominalY != previousAimTargetY
                    || shot.hasCalibration() != previousTableSolutionActive) {
                headingTurnController.reset();
            }
            commandedHeadingRadians = trackingTurret
                    ? turret.nearestReachableChassisHeadingRadians(targetHeadingRadians, pose.getHeading(),
                            TURRET_CHASSIS_ASSIST_MARGIN_DEGREES)
                    : targetHeadingRadians - turret.getChassisAimOffsetRadians();
            headingErrorRadians = normalizeRadians(commandedHeadingRadians - pose.getHeading());
            if (Double.isFinite(commandedHeadingRadians) && Double.isFinite(angularVelocityRadiansPerSecond)) {
                turn = calculateAutomaticTurn(
                        pose, commandedHeadingRadians, headingErrorRadians,
                        angularVelocityRadiansPerSecond, AIM_TURN_KP_PER_DEGREE);
                turnMode = trackingTurret ? "TURRET REACH ASSIST" : "SHOOT TARGET";
            } else {
                chassisAimActive = false;
                turnMode = "MANUAL / INVALID AIM";
            }
        } /* else if (ENABLE_DPAD_TURNING) {
            if (gamepad1.dpad_up) {
                commandedHeadingRadians =
                        Math.toRadians(DPAD_UP_HEADING_DEGREES);
                turnMode = "DPAD UP";
            } else if (gamepad1.dpad_left) {
                commandedHeadingRadians =
                        Math.toRadians(DPAD_LEFT_HEADING_DEGREES);
                turnMode = "DPAD LEFT";
            } else if (gamepad1.dpad_down) {
                commandedHeadingRadians =
                        Math.toRadians(DPAD_DOWN_HEADING_DEGREES);
                turnMode = "DPAD DOWN";
            } else if (gamepad1.dpad_right) {
                commandedHeadingRadians =
                        Math.toRadians(DPAD_RIGHT_HEADING_DEGREES);
                turnMode = "DPAD RIGHT";
            }

            if (Double.isFinite(commandedHeadingRadians)) {
                headingErrorRadians = normalizeRadians(
                        commandedHeadingRadians - pose.getHeading()
                );
                turn = calculateAutomaticTurn(
                        pose,
                        commandedHeadingRadians,
                        headingErrorRadians,
                        angularVelocityRadiansPerSecond,
                        CARDINAL_TURN_KP_PER_DEGREE
                );
            }
        } */

        telemetry.addData("Chassis aim assist", "%s / %s", turnMode,
                Double.isFinite(commandedHeadingRadians)
                        ? String.format(Locale.US, "target %.1f deg", Math.toDegrees(commandedHeadingRadians))
                        : chassisAimActive ? "TARGET UNAVAILABLE" : "MANUAL (no turn target)");
        automaticTurnWasActive = chassisAimActive;
        previousUsePedroAimPidf = USE_PEDRO_AIM_PIDF;
        // Smoothly changing table offsets must not re-prime Pedro's PIDF every loop.
        previousAimTargetX = shot.nominalX;
        previousAimTargetY = shot.nominalY;
        previousTableSolutionActive = shot.hasCalibration();

        PedroComponent.follower().setTeleOpDrive(
                drive,
                strafe,
                turn,
                false // Field centric
        );

        boolean intakeStartPressed = gamepad1.aWasPressed() || gamepad2.aWasPressed();
        boolean stopFeedWasPressed =
                gamepad1.xWasPressed() || gamepad2.xWasPressed();
        if (stopFeedWasPressed) {
            shotSequence.cancel();
        }
        intake.updateTeleopCollectionInputs(intakeStartPressed, gamepad2.a,
                stopFeedWasPressed, gamepad1.b || gamepad2.b,
                flower.getPosition() == FlowerIntakeSubsystem2026.Position.DOWN,fullSpeedIntakeReverse);
        double movingRpmCompensation =
                calculateMovingRpmCompensation(
                        pose, shot,
                        PedroComponent.follower()
                                .getVelocity().getXComponent(),
                        PedroComponent.follower()
                                .getVelocity().getYComponent()
                );

        double compensatedRpm = Math.max(
                0.0,
                shot.rpm + movingRpmCompensation
        );

        updateShooterForCurrentVolley(compensatedRpm);

        // Calculate shooting range before processing trigger inputs.
        boolean limitsValid = Double.isFinite(MIN_SHOOT_DISTANCE_INCHES)
                && Double.isFinite(MAX_SHOOT_DISTANCE_INCHES)
                && MIN_SHOOT_DISTANCE_INCHES >= 0 && MAX_SHOOT_DISTANCE_INCHES >= 0
                && (MIN_SHOOT_DISTANCE_INCHES == 0 || MAX_SHOOT_DISTANCE_INCHES == 0
                || MIN_SHOOT_DISTANCE_INCHES <= MAX_SHOOT_DISTANCE_INCHES);
        boolean tooClose = limitsValid && MIN_SHOOT_DISTANCE_INCHES > 0
                && targetDistanceInches < MIN_SHOOT_DISTANCE_INCHES;
        boolean tooFar = limitsValid && MAX_SHOOT_DISTANCE_INCHES > 0
                && targetDistanceInches > MAX_SHOOT_DISTANCE_INCHES;

        double shooterHeadingError = normalizeRadians(targetHeadingRadians
                - turret.getChassisAimOffsetRadians() - pose.getHeading());
        double shootingAimError = trackingTurret ? turret.getAimErrorDegrees()
                : Math.toDegrees(shooterHeadingError);
        boolean aimAllowsFeed = shootingAimAllowsFeed(
                !trackingTurret || turret.isTargetReachable(), shootingAimError);
        telemetry.addData("Starting shot aim gate", "%s / error %.1f deg / limit %.1f deg",
                aimAllowsFeed ? "ALLOWED" : "BLOCKED", shootingAimError, SHOOT_AIM_TOLERANCE_DEGREES);
        double shootingVelocityX = PedroComponent.follower().getVelocity().getXComponent();
        double shootingVelocityY = PedroComponent.follower().getVelocity().getYComponent();
        boolean motionAllowsFeed = shootingMotionAllowsFeed(shootingVelocityX, shootingVelocityY,
                angularVelocityRadiansPerSecond, System.nanoTime());
        turret.setIntegralChassisMotion(shootingVelocityX, shootingVelocityY, angularVelocityRadiansPerSecond);
        telemetry.addData("Starting shot motion gate", "%s / %.1f of %.1f in/s / %.1f of %.1f deg/s",
                motionAllowsFeed ? "ALLOWED" : "WAITING/BLOCKED",
                Math.hypot(shootingVelocityX, shootingVelocityY), MAX_SHOOT_TRANSLATION_IPS,
                Math.abs(Math.toDegrees(angularVelocityRadiansPerSecond)), MAX_SHOOT_ROTATION_DEGREES_PER_SECOND);
        // These conditions gate the initial feed. Once feeding starts, finish the volley.
        boolean distanceValid = limitsValid && Double.isFinite(targetDistanceInches);
        boolean startingShotAllowed = distanceValid && !tooClose && !tooFar
                && turret.canShoot() && aimAllowsFeed && motionAllowsFeed;
        startingGateReason = !distanceValid ? "INVALID_DISTANCE" : tooClose ? "TOO_CLOSE"
                : tooFar ? "TOO_FAR" : !turret.canShoot() ? "TURRET_STARTUP"
                : !aimAllowsFeed ? "AIM" : !motionAllowsFeed ? "CHASSIS_MOTION" : "READY";
        boolean canFire = updateShotPermission(startingShotAllowed, firingRequested,
                stopFeedWasPressed, selectedFeedPowers(shot));
        telemetry.addData("Shot RPM hold", shotRpmHeld ? String.format(Locale.US,"HELD %.0f RPM",heldShotRpm) : "LIVE MAP");
        telemetry.addData("Starting shot RPM gate", "%s / error %.0f RPM / limit %.0f RPM",
                rpmReadyForShot ? "READY" : "WAITING", shooter.getTargetFlywheelRpm()
                        - shooter.getMeasuredFlywheelRpm(), SHOOT_RPM_READY_TOLERANCE);
        telemetry.addData("Shot permission phase", shotSequence.isActive() && shotSequence.getFeedStartNanos() != 0
                ? "FINISHING VOLLEY" : "CHECKING START CONDITIONS");
        telemetry.addData("Full-gate backoff",intake.getFullGateBackoffState());
        telemetry.addData("Gate pre-opened at capacity",intake.isGatePreopenedForFullInventory());
        telemetry.addData("Waiting to shoot / collection paused", intake.isWaitingForShotPermission());

        boolean rangeWarning = SHOOT_RANGE_WARNINGS_ENABLED && (!distanceValid || tooClose || tooFar)
                && (!SHOOT_RANGE_WARNING_ONLY_WHILE_AIMING_OR_FIRING
                || aimRequested || firingRequested || shotSequence.isActive());
        // Always calculate manual chassis alignment too; a default heading error of zero
        // does not mean the robot is pointing at the goal.
        boolean aligned = turret.canShoot() && (trackingTurret ? turret.isAimAligned()
                : Math.abs(Math.toDegrees(shooterHeadingError)) <= LED_AIM_TOLERANCE_DEGREES
                && Math.abs(Math.toDegrees(angularVelocityRadiansPerSecond))
                <= LED_AIM_MAX_YAW_DEGREES_PER_SECOND);
        boolean showAlignment = distanceValid && !tooClose && !tooFar && aligned
                && (aimRequested || shooter.isEnabled() || firingRequested || shotSequence.isActive())
                && !intake.isJamReversing() && !stopFeedWasPressed;
        long feedbackNow = System.nanoTime();
        if (!showAlignment) ledAimAlignedSinceNanos = 0L;
        else if (ledAimAlignedSinceNanos == 0L) ledAimAlignedSinceNanos = feedbackNow;
        leds.setShootingFeedback(rangeWarning, showAlignment
                && (feedbackNow - ledAimAlignedSinceNanos) / 1e9 >= LED_AIM_HOLD_SECONDS);
        String shootingRangeStatus = !SHOOT_RANGE_WARNINGS_ENABLED ? "DISABLED"
                : !limitsValid ? "INVALID LIMITS"
                : MIN_SHOOT_DISTANCE_INCHES == 0 && MAX_SHOOT_DISTANCE_INCHES == 0 ? "SET MIN/MAX LIMITS"
                : !Double.isFinite(targetDistanceInches) ? "UNKNOWN DISTANCE"
                : tooClose ? "TOO CLOSE" : tooFar ? "TOO FAR" : "IN RANGE";

        logging.setShotContext(targetX, targetY, aimRequested,
                shotSequence.isTriggerPressed(gamepad1.right_trigger, gamepad2.right_trigger), canFire);
        logging.setMovingRpmContext(shot.rpm, movingRpmCompensation, compensatedRpm);
        logging.setShotTuningContext(shot.automaticMapRpm, shot.automaticMapAimX, shot.tuning,
                selectedFeedPowers(shot));
        logging.setShotRpmReady(rpmReadyForShot);
        logging.setShotGateDiagnostics(rpmGateReason, shotPermissionReason);
        logging.setHeldShotRpm(shotRpmHeld ? heldShotRpm : Double.NaN);
        logging.update(pose, PedroComponent.follower(), "TELEOP", turnMode, shot.source);
        int entryEvidence=intake.getIncomingBallEvidenceCount();
        boolean entryHistory=intake.hasEntryArrivalHistory();
        if(entryEvidence!=lastEntryEvidence||entryHistory!=lastEntryHistory) {
            logging.event("INTAKE_ENTRY_EVIDENCE","arrivals="+entryEvidence+" entry_history="+entryHistory
                    +" beam_mask="+intake.getCachedBeamMask()+" tracked="+intake.getBallCount());
            lastEntryEvidence=entryEvidence;lastEntryHistory=entryHistory;
        }
        if (shotSequence.startedThisUpdate()) {
            IntakeWithSensorsSubsystem2026.ShotFeedPowers feed = selectedFeedPowers(shot);
            logging.event("SHOT_SETTINGS", String.format(Locale.US,
                    "robot_x=%.3f robot_y=%.3f distance_in=%.3f target_x=%.3f target_y=%.3f "
                            + "base_rpm=%.1f requested_rpm=%.1f intake_power=%.3f transfer_power=%.3f feeder_power=%.3f preferred_aim_x=%.3f preferred_aim_y=%.3f goal_rule=%s source=%s",
                    pose.getX(), pose.getY(), shot.distanceInches, shot.aimX, shot.aimY,
                    shot.baseRpm, compensatedRpm, feed.intake, feed.transfer, feed.feeder,
                    shot.preferredAimX, shot.preferredAimY, shot.visualGoalRule, shot.source));
            if (shot.tuning) {
                tuningRecorder.stage(new ShotTuningRecorder2026.Sample(
                        shotSequence.getSequenceCount(), System.currentTimeMillis(), pose.getX(), pose.getY(),
                        Math.toDegrees(pose.getHeading()), shot.distanceInches, shot.aimX, shot.aimY,
                        compensatedRpm, feed.intake, feed.transfer, feed.feeder,
                        shooter.getMeasuredFlywheelRpm(), shooter.getBatteryVoltageFiltered(),
                        shotSequence.getStartBallCount(), shotSequence.getActiveFeedSeconds(),
                        shotSequence.getActiveGateOpenDelaySeconds()));
            } else {
                tuningRecorder.discardPending();
            }
        }
        tuningRecorder.observeSettings(shot.tuning, compensatedRpm, shot.aimX, shot.aimY);
        if (!shotSequence.isActive()) tuningRecorder.finishVolley(
                shotSequence.getSequenceCount(), shotSequence.getEndReason());
        if (tuningRecorder.captureRequested(shot.tuning, gamepad2.y, ShotTable.CAPTURE_REQUEST_ID)) {
            ShotTuningRecorder2026.Sample kept = keepTuningVolley(tuningRecorder);
            if (kept != null) {
                logging.event("SHOT_MAP_KEEP", kept.logNote());
            }
        }
        if (SHOT_TUNING_TELEMETRY_ONLY || ShotTable.TUNING_MODE) {
            addShotTuningTelemetry(pose, shot, movingRpmCompensation,
                    shootingRangeStatus, canFire);
            telemetry.update();
            return;
        }

        logging.addTelemetry(telemetry);
        telemetry.addData("Moving RPM compensation", "%+.1f", movingRpmCompensation);
        telemetry.addData("Compensated RPM", "%.1f", compensatedRpm);
        telemetry.addData("Pose X", "%.1f in", pose.getX());
        addShotSettingsTelemetry(shot);
        addShootingRangeTelemetry(shootingRangeStatus);
        turret.addTelemetry(telemetry);
        telemetry.addData("Pose Y", "%.1f in", pose.getY());
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(pose.getHeading()));
        telemetry.addData("Turn mode", turnMode);
        telemetry.addData("Aim controller", USE_PEDRO_AIM_PIDF ? "PEDRO PIDF" : "CUSTOM PD");
        telemetry.addData("Custom aim gains", "P %.5f | D %.5f", AIM_TURN_KP_PER_DEGREE,
                AIM_TURN_KD_PER_DEGREE_PER_SECOND);
        telemetry.addData("Turn yaw rate", "%.1f deg/s", Math.toDegrees(angularVelocityRadiansPerSecond));
        telemetry.addData("Turn power", "base %.3f | command %.3f", automaticTurnRawPower, turn);
        telemetry.addData("Turn friction", "minimum %.3f | kS %.3f", AUTO_TURN_MIN_POWER, AUTO_TURN_KS);
        telemetry.addData(
                "Turn target",
                Double.isFinite(commandedHeadingRadians)
                        ? String.format(
                        "%.1f deg",
                        Math.toDegrees(commandedHeadingRadians)
                )
                        : "MANUAL"
        );
        telemetry.addData(
                "Turn error",
                "%.1f deg",
                Math.toDegrees(headingErrorRadians)
        );
        telemetry.addData(
                "Shooting target",
                "aim (%.1f, %.1f), nominal distance %.1f in",
                targetX,
                targetY,
                targetDistanceInches
        );
        telemetry.addData(
                "Goal field heading",
                "%.2f deg",
                Math.toDegrees(targetHeadingRadians)
        );

        telemetry.addData(
                "Robot field heading",
                "%.2f deg",
                Math.toDegrees(pose.getHeading())
        );

        telemetry.addData(
                "Relative goal heading",
                "%.2f deg",
                Math.toDegrees(
                        normalizeRadians(
                                targetHeadingRadians - pose.getHeading()
                        )
                )
        );

        telemetry.addData(
                "Turret requested angle",
                "%.2f deg",
                turret.getLoggingController().getTarget()
        );
        telemetry.addData("Alliance", GlobalRobotData.allianceSide);
        telemetry.addData("Pose source", startedFromAuton ? "AUTON" : "DEFAULT");
        telemetry.addData("Flower intake", flower.getPosition());
        telemetry.addData(
                "Flower servo position",
                "%.3f",
                flower.getServoPosition()
        );
        telemetry.addData("Tracked balls", "%d / 4", intake.getBallCount());
        telemetry.addData(
                "Ball-count LEDs",
                "%s (%.0f us)",
                leds.getActivePreset(),
                leds.getTargetPulseUs()
        );
        telemetry.addData(
                "Ball tracking",
                IntakeWithSensorsSubsystem2026.ENABLE_BALL_TRACKING
                        ? "ENABLED"
                        : "IGNORED"
        );
        telemetry.addData(
                "Ball sensors",
                "shooter %s | middle-high %s | middle-low %s | entry %s",
                beamState(intake.isBallAtShooterBeamBroken()),
                beamState(intake.isMiddleHighBeamBroken()),
                beamState(intake.isMiddleLowBeamBroken()),
                beamState(intake.isIntakeEntryBeamBroken()),
                beamState(intake.isIntakeEntryBeamBroken()));
        telemetry.addData(
                "Tracked positions",
                "shooter %s | middle-high %s | middle-low %s | entry %s",
                occupancyState(intake.isShooterPositionOccupied()),
                occupancyState(intake.isMiddleHighPositionOccupied()),
                occupancyState(intake.isMiddleLowPositionOccupied()),
                occupancyState(intake.isIntakeEntryPositionOccupied())
        );
        telemetry.addData("Intake mode", intake.getIntakeMode());
        telemetry.addData("Jam reverse", intake.isJamReversing());
        telemetry.addData(
                "Transfer",
                intake.isTransferStoppedForCapacity()
                        ? "STOPPED - UPPER 2 FULL"
                        : (intake.isFeedingToShooter() ? "FEEDING SHOOTER" : "NORMAL")
        );
        telemetry.addData(
                "Intake capacity stop",
                intake.isIntakeStoppedForCapacity()
                        ? "STOPPED - 4 BALLS"
                        : "NOT FULL"
        );
        telemetry.addData("Intake target motor RPM", "%.0f", intake.getAppliedIntakeRpm());
        telemetry.addData("Intake measured motor RPM", "%.0f", intake.getMeasuredIntakeMotorRpm());
        telemetry.addData("Intake measured shaft RPM", "%.0f", intake.getMeasuredIntakeShaftRpm());
        telemetry.addData("Transfer target motor RPM", "%.0f", intake.getAppliedTransferRpm());
        telemetry.addData("Transfer measured motor RPM", "%.0f", intake.getMeasuredTransferMotorRpm());
        telemetry.addData("Transfer measured shaft RPM", "%.0f", intake.getMeasuredTransferShaftRpm());
        telemetry.addData("Shoot intake power", "%.2f", intake.getAppliedIntakePower());
        telemetry.addData("Shoot transfer power", "%.2f", intake.getAppliedTransferPower());
        telemetry.addData("Feeder target / measured motor RPM", "%.0f / %.0f", intake.getAppliedFeederRpm(), intake.getMeasuredFeederMotorRpm());
        telemetry.addData("Feeder top beam stop / delay ms", "%s / %.0f", intake.isFeederStoppedForBeam(), IntakeWithSensorsSubsystem2026.FEEDER_STOP_DELAY_MS);
        telemetry.addData("Shoot feeder power", "%.2f", intake.getAppliedFeederPower());
        telemetry.addData("Shooter gate", "%.3f", intake.getGatePosition());
        telemetry.addData("Shot sequence active", shotSequence.isActive());
        telemetry.addData(
                "Shot sequence time",
                "%.2f / %.2f sec",
                shotSequence.getElapsedSeconds(),
                shotSequence.getActiveFeedSeconds()
        );
        telemetry.addData("Shot boost active", shotSequence.isBoostActive());
        telemetry.addData("Shooter", shooter.isEnabled() ? "ON" : "OFF");
        telemetry.addData("Shooter target flywheel RPM", "%.0f", shooter.getTargetFlywheelRpm());
        telemetry.addData("Shooter measured flywheel RPM", "%.0f", shooter.getMeasuredFlywheelRpm());
        telemetry.addData("Shooter target motor RPM", "%.0f", shooter.getTargetMotorRpm());
        telemetry.addData("Shooter measured motor RPM", "%.0f", shooter.getMeasuredMotorRpm());
        telemetry.addData("Shooter RPM error", "%.0f", shooter.getErrorRpm());
        telemetry.addData(
                "Shooter PID + FF",
                "P %.3f  I %.3f  D %.3f  FF %.3f",
                shooter.getPTerm(),
                shooter.getITerm(),
                shooter.getDTerm(),
                shooter.getFeedforward()
        );
        telemetry.addData(
                "Shooter power",
                "requested %.3f  applied %.3f",
                shooter.getOutputBeforeSlew(),
                shooter.getAppliedPower()
        );
        telemetry.addData(
                "Shooter limiting",
                "slew %s  saturated %s",
                shooter.wasSlewLimited(),
                shooter.isCommandSaturated()
        );
        telemetry.addData(
                "Shooter battery",
                "raw %.2f V  filtered %.2f V  gain %.3f",
                shooter.getBatteryVoltageRaw(),
                shooter.getBatteryVoltageFiltered(),
                shooter.getVoltageCompGain()
        );
        telemetry.addData("Shooter current", "%.2f A", shooter.getMotorCurrentAmps());
        telemetry.update();
    }

    @Override
    public void onStop() {
        if (tuningRecorder != null) tuningRecorder.close();
        logging.stop();
        LEDControlSubsystem2026.INSTANCE.setShootingFeedback(false, false);
        TurretSubsystem2026.INSTANCE.stop();
        shotSequence.cancel();
        IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();
        resetShotRpmHold();
        ShooterSubsystem2026.INSTANCE.stop();
        super.onStop();
    }

    static Pose configuredStartingPose() {
        return new Pose(
                START_X_INCHES,
                START_Y_INCHES,
                Math.toRadians(START_HEADING_DEGREES)
        );
    }

    private static double calculateMovingRpmCompensation(
            double robotX,
            double robotY,
            double targetX,
            double targetY,
            double velocityX,
            double velocityY) {

        if (!ENABLE_MOVING_SHOT_COMPENSATION
                || !Double.isFinite(velocityX)
                || !Double.isFinite(velocityY)) {
            return 0.0;
        }

        double currentDistance = Math.hypot(
                targetX - robotX,
                targetY - robotY
        );

        double predictedX = robotX
                + velocityX * SHOOTER_LOOKAHEAD_SECONDS;

        double predictedY = robotY
                + velocityY * SHOOTER_LOOKAHEAD_SECONDS;

        double predictedDistance = Math.hypot(
                targetX - predictedX,
                targetY - predictedY
        );

        double distanceDifference =
                predictedDistance - currentDistance;

        double rpmCompensation =
                distanceDifference * REGRESSION_RPM_PER_INCH;

        return Math.max(
                -MAX_MOVING_RPM_COMPENSATION,
                Math.min(
                        MAX_MOVING_RPM_COMPENSATION,
                        rpmCompensation
                )
        );
    }

    static boolean chassisAimRequested(boolean trackingTurret, boolean aimBumper, boolean fireTrigger,
                                        boolean stopHeld, boolean reverseHeld) {
        return aimBumper || (trackingTurret && fireTrigger && !stopHeld && !reverseHeld);
    }

    private static boolean validShootingMotionSettings() {
        return Double.isFinite(MAX_SHOOT_TRANSLATION_IPS) && MAX_SHOOT_TRANSLATION_IPS >= 0
                && Double.isFinite(MAX_SHOOT_ROTATION_DEGREES_PER_SECOND)
                && MAX_SHOOT_ROTATION_DEGREES_PER_SECOND >= 0
                && Double.isFinite(SHOOT_MOTION_SETTLE_SECONDS) && SHOOT_MOTION_SETTLE_SECONDS >= 0;
    }

    boolean shootingMotionAllowsFeed(double vx, double vy, double angularVelocityRadians, long nowNanos) {
        if (!validShootingMotionSettings() || !Double.isFinite(vx) || !Double.isFinite(vy)
                || !Double.isFinite(angularVelocityRadians)
                || Math.hypot(vx, vy) > MAX_SHOOT_TRANSLATION_IPS
                || Math.abs(Math.toDegrees(angularVelocityRadians)) > MAX_SHOOT_ROTATION_DEGREES_PER_SECOND) {
            shootMotionWithinLimitsSinceNanos = 0L;
            return false;
        }
        if (shootMotionWithinLimitsSinceNanos == 0L || nowNanos < shootMotionWithinLimitsSinceNanos)
            shootMotionWithinLimitsSinceNanos = nowNanos;
        return (nowNanos - shootMotionWithinLimitsSinceNanos) / 1e9 >= SHOOT_MOTION_SETTLE_SECONDS;
    }

    /** Gate preparation still requires permission; an actual feed is committed until completion. */
    private boolean updateShotPermission(boolean startingConditionsMet, boolean triggerHeld,
                                         boolean stopPressed,
                                         IntakeWithSensorsSubsystem2026.ShotFeedPowers feedPowers) {
        IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
        boolean interrupted = stopPressed || intake.isJamReversing();
        rpmReadyForShot = shootingRpmAllowsFeed(System.nanoTime());
        boolean gateDelayValid = Double.isFinite(SHOOT_GATE_OPEN_DELAY_SECONDS) && SHOOT_GATE_OPEN_DELAY_SECONDS >= 0;
        boolean canStart = startingConditionsMet && rpmReadyForShot && gateDelayValid && !interrupted;
        boolean feedingStarted = shotSequence.isActive() && shotSequence.getFeedStartNanos() != 0L;
        ShooterSubsystem2026.INSTANCE.setPreShotRundownRequested(triggerHeld && !interrupted && !feedingStarted);
        boolean tracking=TurretSubsystem2026.MODE==org.firstinspires.ftc.teamcode.util.TurretController2026.Mode.TRACKING;
        boolean settled=firstBallSettlingAllowsFeed(System.nanoTime(),triggerHeld&&!interrupted&&!feedingStarted,
                canStart,tracking&&ENABLE_FIRST_BALL_SETTLE&&!feedingStarted&&canStart&&triggerHeld?TurretSubsystem2026.INSTANCE.getAimErrorDegrees():0);
        canStart=canStart&&settled;
        shotPermissionReason = interrupted ? "STOP_OR_REVERSE" : feedingStarted ? "FEED_COMMITTED"
                : !gateDelayValid ? "INVALID_GATE_DELAY"
                : !startingConditionsMet ? startingGateReason : !rpmReadyForShot ? rpmGateReason : !settled ? "FIRST_BALL_SETTLING" : "READY";
        boolean allowed = !interrupted && (canStart || feedingStarted);
        if (!allowed) shotSequence.cancel();
        shotSequence.update(allowed && triggerHeld, feedPowers, SHOOT_GATE_OPEN_DELAY_SECONDS);
        synchronizeShotRpmHold();
        // Re-evaluate after update: a finished volley can immediately wait for its next start.
        intake.setWaitingForShotPermission(triggerHeld && !shotSequence.isActive() && !canStart);
        return !interrupted && (canStart
                || (shotSequence.isActive() && shotSequence.getFeedStartNanos() != 0L));
    }

    private boolean firstBallSettlingAllowsFeed(long now,boolean requested,boolean eligible,double error) {
        if(!requested || !ENABLE_FIRST_BALL_SETTLE) {
            firstBallSettleSinceNanos=firstBallAlignedSinceNanos=0;return true;
        }
        if(!firstBallSettleConfigValid())return false;
        if(!eligible)return false;
        if(firstBallSettleSinceNanos==0)firstBallSettleSinceNanos=now;
        if(Double.isFinite(error)&&Math.abs(error)<=FIRST_BALL_SETTLE_ERROR_DEGREES) {
            if(firstBallAlignedSinceNanos==0)firstBallAlignedSinceNanos=now;
            if((now-firstBallAlignedSinceNanos)/1e9>=FIRST_BALL_SETTLE_HOLD_SECONDS)return true;
        } else firstBallAlignedSinceNanos=0;
        return (now-firstBallSettleSinceNanos)/1e9>=FIRST_BALL_SETTLE_MAX_SECONDS;
    }
    private static boolean firstBallSettleConfigValid() {
        return Double.isFinite(FIRST_BALL_SETTLE_ERROR_DEGREES)&&FIRST_BALL_SETTLE_ERROR_DEGREES>0
                &&Double.isFinite(FIRST_BALL_SETTLE_HOLD_SECONDS)&&FIRST_BALL_SETTLE_HOLD_SECONDS>=0
                &&Double.isFinite(FIRST_BALL_SETTLE_MAX_SECONDS)&&FIRST_BALL_SETTLE_MAX_SECONDS>=FIRST_BALL_SETTLE_HOLD_SECONDS;
    }

    static boolean shootingAimAllowsFeed(boolean reachable, double errorDegrees) {
        return reachable && Double.isFinite(errorDegrees)
                && Double.isFinite(SHOOT_AIM_TOLERANCE_DEGREES)
                && SHOOT_AIM_TOLERANCE_DEGREES > 0 && SHOOT_AIM_TOLERANCE_DEGREES <= 180
                && Math.abs(errorDegrees) <= SHOOT_AIM_TOLERANCE_DEGREES;
    }

    private void resetRpmReadiness() {
        rpmReadySinceNanos = rpmReadyPreviousSampleNanos = 0;
        rpmReadyTarget = Double.NaN;
        rpmReadyForShot = false; rpmGateReason = "NOT_CHECKED";
    }

    private void resetShotRpmHold() {
        shotRpmHeld = false; heldShotRpm = Double.NaN; heldRpmSequenceId = 0;
    }

    private void synchronizeShotRpmHold() {
        if (!HOLD_RPM_DURING_FEED || !shotSequence.isActive() || shotSequence.getFeedStartNanos() == 0L) {
            resetShotRpmHold();
        } else if (!shotRpmHeld || heldRpmSequenceId != shotSequence.getSequenceCount()) {
            // Capture the actual target already selected when feeding began, not a later pose lookup.
            heldShotRpm = ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm();
            heldRpmSequenceId = shotSequence.getSequenceCount();
            shotRpmHeld = true;
        }
    }

    private void updateShooterForCurrentVolley(double requestedRpm) {
        synchronizeShotRpmHold();
        updateShooter(shotRpmHeld ? heldShotRpm : requestedRpm);
    }

    private boolean rejectRpmReadiness(String reason) {
        resetRpmReadiness(); rpmGateReason = reason; return false;
    }

    boolean shootingRpmAllowsFeed(long nowNanos) {
        if (!ENABLE_SHOOT_RPM_READY_GATE) { resetRpmReadiness(); rpmGateReason = "DISABLED"; return true; }
        ShooterSubsystem2026 shooter = ShooterSubsystem2026.INSTANCE;
        long sample = shooter.getControlSampleNanos();
        double target = shooter.getTargetFlywheelRpm(), measured = shooter.getMeasuredFlywheelRpm();
        if (!validRpmReadinessSettings()) return rejectRpmReadiness("INVALID_RPM_SETTINGS");
        if (!shooter.isEnabled()) return rejectRpmReadiness("SHOOTER_STOPPED");
        if (!Double.isFinite(target) || target <= 0 || !Double.isFinite(measured))
            return rejectRpmReadiness("INVALID_RPM_READING");
        if (sample <= 0 || sample > nowNanos || (nowNanos - sample) / 1e9 > SHOOT_RPM_MAX_SAMPLE_AGE_SECONDS)
            return rejectRpmReadiness("STALE_RPM_SAMPLE");
        if (rpmReadyPreviousSampleNanos > sample || (rpmReadyPreviousSampleNanos != 0
                && (sample-rpmReadyPreviousSampleNanos)/1e9 > SHOOT_RPM_MAX_SAMPLE_AGE_SECONDS)
                || (Double.isFinite(rpmReadyTarget)
                && Math.abs(target-rpmReadyTarget) > SHOOT_RPM_READY_TOLERANCE)) {
            resetRpmReadiness();
        }
        // Entry must earn the tighter band first. Only an already-active preparation gets retention.
        if (shotSequence.isWaitingForGate()) {
            if (Math.abs(target - measured) > SHOOT_RPM_PREPARATION_TOLERANCE
                    || (rpmReadySinceNanos == 0 && Math.abs(target-measured) > SHOOT_RPM_READY_TOLERANCE))
                return rejectRpmReadiness("PREPARATION_OUTSIDE_RPM_BAND");
            rpmReadyPreviousSampleNanos = sample;
            rpmGateReason = "PREPARATION_RETAINED";
            return true;
        }
        // First enter the tight band; retain qualification through one encoder-speed step.
        double entryTolerance = ENABLE_SHOOT_RPM_HYSTERESIS && rpmReadySinceNanos != 0
                ? SHOOT_RPM_PREPARATION_TOLERANCE : SHOOT_RPM_READY_TOLERANCE;
        if (Math.abs(target - measured) > entryTolerance)
            return rejectRpmReadiness("ENTRY_OUTSIDE_RPM_BAND");
        rpmReadyPreviousSampleNanos = sample;
        if (rpmReadySinceNanos == 0) {
            rpmReadySinceNanos = sample;
            rpmReadyTarget = target;
        }
        // Use controller sample time: repeated reads of a frozen sample cannot satisfy the hold.
        boolean ready = (sample - rpmReadySinceNanos) / 1e9 >= SHOOT_RPM_READY_HOLD_SECONDS;
        rpmGateReason = ready ? "ENTRY_READY" : "ENTRY_HOLD";
        return ready;
    }

    private static boolean validRpmReadinessSettings() {
        return Double.isFinite(SHOOT_RPM_READY_TOLERANCE) && SHOOT_RPM_READY_TOLERANCE > 0
                && Double.isFinite(SHOOT_RPM_PREPARATION_TOLERANCE)
                && SHOOT_RPM_PREPARATION_TOLERANCE >= SHOOT_RPM_READY_TOLERANCE
                && Double.isFinite(SHOOT_RPM_READY_HOLD_SECONDS) && SHOOT_RPM_READY_HOLD_SECONDS >= 0
                && Double.isFinite(SHOOT_RPM_MAX_SAMPLE_AGE_SECONDS) && SHOOT_RPM_MAX_SAMPLE_AGE_SECONDS > 0;
    }

    private static void validateShootingFeedbackSettings() {
        if(ENABLE_FIRST_BALL_SETTLE&&!firstBallSettleConfigValid())throw new IllegalArgumentException("Invalid first-ball settling settings");
        if (!Double.isFinite(SHOOT_GATE_OPEN_DELAY_SECONDS) || SHOOT_GATE_OPEN_DELAY_SECONDS < 0)
            throw new IllegalArgumentException("SHOOT_GATE_OPEN_DELAY_SECONDS must be finite and nonnegative");
        if (!validRpmReadinessSettings()) throw new IllegalArgumentException("Invalid initial shooting RPM readiness settings");
        if (!validShootingMotionSettings())
            throw new IllegalArgumentException("Shooting motion limits and settle time must be finite and nonnegative");
        if (!Double.isFinite(TURRET_CHASSIS_ASSIST_MARGIN_DEGREES)
                || TURRET_CHASSIS_ASSIST_MARGIN_DEGREES < 0
                || (TurretSubsystem2026.MODE == org.firstinspires.ftc.teamcode.util.TurretController2026.Mode.TRACKING
                && 2 * TURRET_CHASSIS_ASSIST_MARGIN_DEGREES >= TurretSubsystem2026.MAX_ANGLE_DEGREES
                - TurretSubsystem2026.MIN_ANGLE_DEGREES))
            throw new IllegalArgumentException("TURRET_CHASSIS_ASSIST_MARGIN_DEGREES must leave usable turret travel");
        if (!Double.isFinite(SHOOT_AIM_TOLERANCE_DEGREES)
                || SHOOT_AIM_TOLERANCE_DEGREES <= 0 || SHOOT_AIM_TOLERANCE_DEGREES > 180)
            throw new IllegalArgumentException("SHOOT_AIM_TOLERANCE_DEGREES must be finite and in (0, 180]");
        if (!Double.isFinite(MIN_SHOOT_DISTANCE_INCHES) || MIN_SHOOT_DISTANCE_INCHES < 0
                || !Double.isFinite(MAX_SHOOT_DISTANCE_INCHES) || MAX_SHOOT_DISTANCE_INCHES < 0
                || (MIN_SHOOT_DISTANCE_INCHES > 0 && MAX_SHOOT_DISTANCE_INCHES > 0
                && MIN_SHOOT_DISTANCE_INCHES > MAX_SHOOT_DISTANCE_INCHES)) {
            throw new IllegalArgumentException("Shooting range needs finite min/max >= 0, with min <= max");
        }
        if (!Double.isFinite(LED_AIM_TOLERANCE_DEGREES) || LED_AIM_TOLERANCE_DEGREES <= 0
                || !Double.isFinite(LED_AIM_MAX_YAW_DEGREES_PER_SECOND)
                || LED_AIM_MAX_YAW_DEGREES_PER_SECOND < 0
                || !Double.isFinite(LED_AIM_HOLD_SECONDS) || LED_AIM_HOLD_SECONDS < 0) {
            throw new IllegalArgumentException("LED aim tolerance, yaw limit, or hold time is invalid");
        }
    }

    private void addShootingRangeTelemetry(String status) {
        telemetry.addData("Shooting range", status);
        telemetry.addData("Shooting range limits", "min %.1f / max %.1f in (0 = disabled)",
                MIN_SHOOT_DISTANCE_INCHES, MAX_SHOOT_DISTANCE_INCHES);
        telemetry.addData("Range warning LEDs", LEDControlSubsystem2026.INSTANCE.isShootRangeWarningActive());
        telemetry.addData("Aligned white flash", LEDControlSubsystem2026.INSTANCE.isShootAlignedActive());
    }

    private static void updateShooter(double rpm) {
        // Called only after Play. Feeding permission never turns off the flywheel.
        ShooterSubsystem2026.INSTANCE.spinUp(rpm);
    }

    static ShotSettings calculateShotSettings(Pose pose) {
        return calculateShotSettings(pose,0);
    }

    private double teleopAimElapsedSeconds() {
        return teleopAimStartedNanos==0?0:Math.max(0,(System.nanoTime()-teleopAimStartedNanos)/1e9);
    }

    static ShotSettings calculateShotSettings(Pose pose,double elapsedSeconds) {
        ShotTable.validateConfiguration();
        // Choose aim points using independent robot-position thresholds.
        double nominalX = pose.getX() > SHOOT_TARGET_X_SPLIT
                ? SHOOT_TARGET_X_AFTER
                : SHOOT_TARGET_X;
        double nominalY = pose.getY() > SHOOT_TARGET_Y_SPLIT
                ? SHOOT_TARGET_Y_ABOVE_SPLIT : SHOOT_TARGET_Y;
        double distance = regressionDistanceInches(pose.getX(), pose.getY());
        ShotCalibrationTable2026.Solution table = USE_SHOT_TABLE
                ? ShotCalibrationTable2026.lookup(pose.getX(), pose.getY()) : null;
        ShotTable.Solution map = ShotTable.ENABLED ? ShotTable.lookupDistance(distance,pose.getY()) : null;
        ShotTable.AimSolution aimMap = ShotTable.ENABLED ? ShotTable.lookupAimX(pose.getX(), pose.getY()) : null;
        double baseRpm = map != null ? map.flywheelRpm
                : table == null ? calculateShooterRpmForDistance(distance) : table.flywheelRpm;
        String source = map != null ? (ShotTable.ENABLE_SIDE_RPM_CURVES
                ? (pose.getY()>ShotTable.RPM_FIELD_Y_SPLIT_INCHES ? "UPPER RPM MAP" : "LOWER RPM MAP") : "SHOT MAP") : table != null ? "TABLE"
                : USE_SHOT_TABLE ? "REGRESSION (no valid table rows)" : "REGRESSION";
        IntakeWithSensorsSubsystem2026.ShotFeedPowers feedPowers = map == null ? null
                : new IntakeWithSensorsSubsystem2026.ShotFeedPowers(
                        map.intakePower, map.transferPower, map.feederPower);
        double aimX = aimMap == null ? nominalX : aimMap.targetX;
        if (map != null) table = null; // Never mix legacy Y calibration into the new shot profile.
        double automaticMapRpm = map == null ? Double.NaN : map.flywheelRpm;
        double automaticMapAimX = aimMap == null ? Double.NaN
                : PositionAimTable2026.constrainTarget(pose.getX(),pose.getY(),aimMap.targetX,nominalY).targetX;
        if (ShotTable.ENABLED) {
            if (map == null) source += " (distance map empty/unavailable)";
            if (aimMap != null) source += aimMap.positionBased ? " + POSITION AIM" : " + X MAP";
        }
        if (!Double.isFinite(baseRpm) || baseRpm <= 0) {
            baseRpm = Double.isFinite(SHOOTER_FALLBACK_RPM) ? Math.max(0, SHOOTER_FALLBACK_RPM) : 0;
            table = null;
            source = "FIXED FALLBACK (invalid calculation)";
        }
        double positionRpm=ShotTable.lookupPositionRpmTrim(pose.getX(),pose.getY());
        baseRpm+=positionRpm;
        if(Double.isFinite(automaticMapRpm)) automaticMapRpm+=positionRpm;
        if(positionRpm!=0)source+=" + POSITION RPM "+positionRpm;
        if(IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount()==1) {
            baseRpm+=ShotTable.SINGLE_BALL_RPM_BONUS;
            source+=" + SINGLE BALL RPM "+ShotTable.SINGLE_BALL_RPM_BONUS;
        }
        double trim = Double.isFinite(SHOOTER_RPM_TRIM) ? SHOOTER_RPM_TRIM : 0;
        ShotSettings automatic = new ShotSettings(nominalX, nominalY, distance, baseRpm,
                Math.max(0, baseRpm + trim), table, source,
                aimX, map, aimMap, feedPowers, trim, false, automaticMapRpm, automaticMapAimX, pose.getX(), pose.getY());
        if(ShotTable.ENABLED) automatic=new ShotSettings(automatic,ShotTable.teleopAimXOffset(elapsedSeconds));
        if (!ShotTable.TUNING_MODE) { ShotTable.resetTuningOverrides(); return automatic; }
        IntakeWithSensorsSubsystem2026.ShotFeedPowers defaults=feedPowers;
        if(defaults==null) defaults=new IntakeWithSensorsSubsystem2026.ShotFeedPowers(
                IntakeWithSensorsSubsystem2026.SHOOT_INTAKE_POWER,
                IntakeWithSensorsSubsystem2026.SHOOT_TRANSFER_POWER,IntakeWithSensorsSubsystem2026.SHOOT_FEEDER_POWER);
        if(ShotTable.ENABLE_SINGLE_BALL_FEEDER_OVERRIDE && map!=null && IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount()==1)
            defaults=new IntakeWithSensorsSubsystem2026.ShotFeedPowers(defaults.intake,defaults.transfer,ShotTable.SINGLE_BALL_FEEDER_POWER);
        double[] tuned=ShotTable.resolveTuning(automatic.rpm,automatic.aimX,automatic.aimY,
                defaults.intake,defaults.transfer,defaults.feeder);
        ShotTable.validateConfiguration();
        return new ShotSettings(automatic,tuned);

    }

    private void addShotSettingsTelemetry(ShotSettings shot) {
        telemetry.addData("TeleOp elapsed / aim X offset", "%.1f s / %+.2f in",
                teleopAimElapsedSeconds(),ShotTable.ENABLED?ShotTable.teleopAimXOffset(teleopAimElapsedSeconds()):0);
        telemetry.addData("Shot RPM source", shot.source);
        addPositionAimTelemetry(shot);
        telemetry.addData("Calculated RPM / trim", "%.0f / %+.0f", shot.baseRpm, shot.trimRpm);
        telemetry.addData("Nominal shooting target", "(%.1f, %.1f)", shot.nominalX, shot.nominalY);
        telemetry.addData("Aim delta X / Y", "%+.2f / %+.2f in",
                shot.aimX - shot.nominalX, shot.aimY - shot.nominalY);
        if (shot.table != null) {
            telemetry.addData("Shot table samples / nearest", "%d / %.1f in",
                    shot.table.samplesUsed, shot.table.nearestSampleDistanceInches);
        }
    }

    private void addPositionAimTelemetry(ShotSettings shot) {
        if (shot.aimMap != null && shot.aimMap.positionBased) {
            telemetry.addData("Position aim / nearest / points", "ACTIVE / %.2f in / %d",
                    shot.aimMap.nearestPositionDistanceInches, shot.aimMap.positionPointsUsed);
        } else {
            telemetry.addData("Position aim", "X MAP / no local correction");
        }
    }

    private static ShotTuningRecorder2026.Sample keepTuningVolley(ShotTuningRecorder2026 recorder) {
        ShotTuningRecorder2026.Sample kept=recorder.keepLastCompleted();
        if(kept!=null) ShotTable.resetTuningOverrides();
        return kept;
    }

    /** Compact tuning page; detailed diagnostics remain in the logs and normal page. */
    private void addShotTuningTelemetry(Pose pose, ShotSettings shot, double movingRpm,
                                       String rangeStatus, boolean canFire) {
        ShooterSubsystem2026 shooter = ShooterSubsystem2026.INSTANCE;
        IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
        telemetry.addLine("SHOT TUNING | GP2 Y keeps last completed tuning volley");
        telemetry.addData("Shot source", shot.source);
        telemetry.addData("Pinned tuning fields", ShotTable.tuningOverrideStatus());
        telemetry.addData("Resume automatic", "Increment ShotTable.TUNING_RESET_REQUEST_ID");
        telemetry.addData("Visual goal rule / preferred X,Y", "%s / %.2f, %.2f",
                shot.visualGoalRule, shot.preferredAimX, shot.preferredAimY);
        telemetry.addData("Map reference RPM / aim X", "%.0f / %.2f (before trim/motion)",
                shot.automaticMapRpm, shot.automaticMapAimX);
        addPositionAimTelemetry(shot);
        telemetry.addData("Robot X / Y / heading", "%.1f / %.1f in / %.1f deg",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        telemetry.addData("Distance / target X / Y", "%.1f / %.2f / %.2f in",
                shot.distanceInches, shot.aimX, shot.aimY);
        telemetry.addData("Flywheel target / measured RPM", "%.0f / %.0f (%s)",
                shooter.getTargetFlywheelRpm(), shooter.getMeasuredFlywheelRpm(),
                shooter.isEnabled() ? "ON" : "OFF");
        telemetry.addData("Base / trim / motion RPM", "%.0f / %+.0f / %+.0f",
                shot.baseRpm, shot.trimRpm, movingRpm);
        IntakeWithSensorsSubsystem2026.ShotFeedPowers feed = selectedFeedPowers(shot);
        telemetry.addData(shotSequence.isActive() ? "Volley feed I / T / F" : "Next feed I / T / F", "%.3f / %.3f / %.3f",
                feed.intake, feed.transfer, feed.feeder);
        if (shot.map != null) telemetry.addData("Distance rows / endpoint hold", "%.1f..%.1f in / %s",
                shot.map.lowerDistanceInches, shot.map.upperDistanceInches, shot.map.clamped);
        if (shot.aimMap != null) telemetry.addData("Robot X rows / endpoint hold", "%.1f..%.1f in / %s",
                shot.aimMap.lowerRobotX, shot.aimMap.upperRobotX, shot.aimMap.clamped);
        telemetry.addData("Feed cutoff / passes / end", "%s / %d of 4 / %s",
                shotSequence.isActiveShotPassLimitEnabled() ? "4 PASSES + TIMER" : "TIMER",
                shotSequence.getDetectedShotPasses(), shotSequence.getEndReason());
        telemetry.addData("Feed phase / elapsed", "%s / %.2f s",
                shotSequence.isWaitingForGate() ? "GATE WAIT"
                        : shotSequence.isActive() ? "FEEDING" : "IDLE",
                shotSequence.getElapsedSeconds());
        telemetry.addData("Feed duration / gate position", "%.2f s / %.3f",
                shotSequence.isActive() ? shotSequence.getActiveFeedSeconds()
                        : ShotSequenceController2026.FEED_SECONDS,
                intake.getGatePosition());
        telemetry.addData("Range / feed permitted", "%s / %s", rangeStatus, canFire);
        telemetry.addData("Turret state / aligned", "%s / %s",
                TurretSubsystem2026.INSTANCE.getLoggingController().getState(),
                TurretSubsystem2026.INSTANCE.isAimAligned());
        telemetry.addData("Tracked balls / battery", "%d / %.2f V",
                intake.getBallCount(), shooter.getBatteryVoltageFiltered());
        if (tuningRecorder != null) {
            telemetry.addData("Points kept / exported", "%d / %d",
                    tuningRecorder.getKeptCount(), tuningRecorder.getExportedCount());
            telemetry.addData("Capture status", tuningRecorder.getStatus());
            if (tuningRecorder.getKeptCount() > 0)
                telemetry.addData("Export folder", "FIRST/shot_tuning2026/%s",
                        tuningRecorder.getDirectory().getName());
        }
    }

    static final class ShotSettings {
        final double nominalX, nominalY, aimX, aimY, distanceInches, baseRpm, rpm;
        final ShotCalibrationTable2026.Solution table;
        final String source;
        final ShotTable.Solution map;
        final ShotTable.AimSolution aimMap;
        final IntakeWithSensorsSubsystem2026.ShotFeedPowers feedPowers;
        final double trimRpm, automaticMapRpm, automaticMapAimX;
        final boolean tuning;
        final double preferredAimX, preferredAimY;
        final String visualGoalRule;

        ShotSettings(double nominalX, double nominalY, double distance, double baseRpm, double rpm,
                     ShotCalibrationTable2026.Solution table, String source, double aimX,
                     ShotTable.Solution map, ShotTable.AimSolution aimMap,
                     IntakeWithSensorsSubsystem2026.ShotFeedPowers feedPowers,
                     double trimRpm, boolean tuning, double automaticMapRpm, double automaticMapAimX,
                     double robotX, double robotY) {
            this.nominalX = nominalX;
            this.nominalY = nominalY;
            preferredAimX = aimX;
            preferredAimY = nominalY + (table == null ? 0 : table.deltaAimY);
            PositionAimTable2026.ConstrainedTarget constrained = !tuning && ShotTable.ENABLED
                    ? PositionAimTable2026.constrainTarget(robotX,robotY,preferredAimX,preferredAimY) : null;
            this.aimX = constrained == null ? preferredAimX : constrained.targetX;
            aimY = constrained == null ? preferredAimY : constrained.targetY;
            visualGoalRule = constrained == null ? "BYPASSED" : constrained.reason;
            distanceInches = distance;
            this.baseRpm = baseRpm;
            this.rpm = rpm;
            this.table = table;
            this.source = source + (!visualGoalRule.equals("DISABLED") && !visualGoalRule.equals("BYPASSED")
                    ? " + VISUAL INTERIOR " + visualGoalRule : "");
            this.map = map;
            this.aimMap = aimMap;
            this.feedPowers = feedPowers;
            this.automaticMapRpm = automaticMapRpm;
            this.automaticMapAimX = automaticMapAimX;
            this.trimRpm = trimRpm;
            this.tuning = tuning;
        }

        private ShotSettings(ShotSettings s,double aimOffset) {
            nominalX=s.nominalX;nominalY=s.nominalY;distanceInches=s.distanceInches;
            preferredAimX=s.preferredAimX;preferredAimY=s.preferredAimY;
            aimX=s.aimX+aimOffset;aimY=s.aimY;baseRpm=s.baseRpm;rpm=s.rpm;
            table=s.table;map=s.map;aimMap=s.aimMap;feedPowers=s.feedPowers;trimRpm=s.trimRpm;tuning=s.tuning;
            automaticMapRpm=s.automaticMapRpm;automaticMapAimX=s.automaticMapAimX+aimOffset;
            visualGoalRule=s.visualGoalRule;source=s.source+" + TELEOP AIM X OFFSET "+aimOffset;
        }

        private ShotSettings(ShotSettings automatic,double[] tuned) {
            nominalX=automatic.nominalX;nominalY=automatic.nominalY;distanceInches=automatic.distanceInches;
            preferredAimX=automatic.aimX;preferredAimY=automatic.aimY;
            aimX=tuned[1];aimY=tuned[2];baseRpm=rpm=tuned[0];table=null;map=null;aimMap=null;
            feedPowers=new IntakeWithSensorsSubsystem2026.ShotFeedPowers(tuned[3],tuned[4],tuned[5]);
            trimRpm=0;tuning=true;automaticMapRpm=automatic.automaticMapRpm;automaticMapAimX=automatic.aimX;
            visualGoalRule="TUNING_FINAL";source="TUNING: "+ShotTable.tuningOverrideStatus();
        }

        boolean hasCalibration() { return table != null || map != null || aimMap != null || tuning; }
    }

    private IntakeWithSensorsSubsystem2026.ShotFeedPowers selectedFeedPowers(ShotSettings shot) {
        if (shotSequence.isActive() && shotSequence.getActiveFeedPowers() != null)
            return shotSequence.getActiveFeedPowers();
        if (shot.feedPowers != null) {
            // Capture at volley start, before feeding clears tracked occupancy. Keep manual
            // tuning exact and never infer a last ball from a count that was cleared for feeding.
            if (ShotTable.ENABLE_SINGLE_BALL_FEEDER_OVERRIDE && shot.map != null && IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount() == 1)
                return new IntakeWithSensorsSubsystem2026.ShotFeedPowers(
                        shot.feedPowers.intake, shot.feedPowers.transfer, ShotTable.SINGLE_BALL_FEEDER_POWER);
            return shot.feedPowers;
        }
        return new IntakeWithSensorsSubsystem2026.ShotFeedPowers(
                IntakeWithSensorsSubsystem2026.SHOOT_INTAKE_POWER,
                IntakeWithSensorsSubsystem2026.SHOOT_TRANSFER_POWER,
                IntakeWithSensorsSubsystem2026.SHOOT_FEEDER_POWER);
    }

    private static double calculateMovingRpmCompensation(Pose pose, ShotSettings shot,
                                                        double velocityX, double velocityY) {
        if (shot.tuning || !ENABLE_MOVING_SHOT_COMPENSATION
                || !Double.isFinite(velocityX) || !Double.isFinite(velocityY)) return 0;
        if (shot.map == null) return calculateMovingRpmCompensation(
                pose.getX(), pose.getY(), shot.aimX, shot.aimY, velocityX, velocityY);
        double predictedDistance = regressionDistanceInches(
                pose.getX() + velocityX * SHOOTER_LOOKAHEAD_SECONDS,
                pose.getY() + velocityY * SHOOTER_LOOKAHEAD_SECONDS);
        ShotTable.Solution predicted = ShotTable.lookupDistance(predictedDistance,pose.getY());
        if (predicted == null) return 0;
        return Math.max(-MAX_MOVING_RPM_COMPENSATION,
                Math.min(MAX_MOVING_RPM_COMPENSATION, predicted.flywheelRpm - shot.map.flywheelRpm));
    }

    private static double calculateShooterRpmForDistance(double distanceInches) {
        return REGRESSION_RPM_PER_INCH * distanceInches + REGRESSION_RPM_INTERCEPT;
    }

    /** Shared nominal-target distance for TeleOp and the optional autonomous regression. */
    public static double regressionDistanceInches(double robotX, double robotY) {
        double targetY = robotY > FLOWER_CENTER_Y
                ? RPM_REFERENCE_Y_ABOVE : RPM_REFERENCE_Y_BELOW;
        return Math.hypot(FLOWER_CENTER_X - robotX, targetY - robotY);
    }

    /** Uses the live TeleOp equation/targets, without shot-table data or operator RPM trim. */
    public static double regressionFlywheelRpm(double robotX, double robotY) {
        return calculateShooterRpmForDistance(regressionDistanceInches(robotX, robotY));
    }

    private double calculateAutomaticTurn(
            Pose pose,
            double targetHeadingRadians,
            double headingErrorRadians,
            double angularVelocityRadiansPerSecond,
            double proportionalGainPerDegree
    ) {
        automaticTurnRawPower = USE_PEDRO_AIM_PIDF
                ? headingTurnController.calculatePedro(pose, targetHeadingRadians)
                : HeadingTurnController2026.calculateCustom(
                headingErrorRadians,
                angularVelocityRadiansPerSecond,
                proportionalGainPerDegree,
                AIM_TURN_KD_PER_DEGREE_PER_SECOND,
                AUTO_TURN_TOLERANCE_DEGREES
        );
        return HeadingTurnController2026.applyCompensationAndLimits(
                automaticTurnRawPower,
                headingErrorRadians,
                angularVelocityRadiansPerSecond,
                AUTO_TURN_MIN_POWER,
                AUTO_TURN_KS,
                AUTO_TURN_MAX_POWER,
                AUTO_TURN_TOLERANCE_DEGREES,
                AUTO_TURN_SETTLE_SPEED_DEGREES_PER_SECOND
        );
    }

    private static double normalizeRadians(double angle) {
        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }
        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }
        return angle;
    }

    private static String beamState(boolean broken) {
        return broken ? "BROKEN" : "clear";
    }

    private static String occupancyState(boolean occupied) {
        return occupied ? "OCCUPIED" : "empty";
    }
}

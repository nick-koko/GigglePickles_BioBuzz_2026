package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.util.TurretController2026;
import org.firstinspires.ftc.teamcode.util.TurretAimPrediction2026;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.ftc.ActiveOpMode;

/** 2026 turret integration. CHASSIS_ONLY never maps or commands turret hardware. */
@Configurable
public final class TurretSubsystem2026 implements Subsystem {
    public static final TurretSubsystem2026 INSTANCE = new TurretSubsystem2026();

    // Select before Init. FIXED uses only the two servos, so it also works without encoders.
    public static TurretController2026.Mode MODE = TurretController2026.Mode.TRACKING;
    public static String LEFT_SERVO_NAME = "Lurret";
    public static String RIGHT_SERVO_NAME = "Rurret";
    // Read only: this is also a drive motor. Never reset its count or change its mode/direction here.
    public static String ENCODER_NAME = "back_left";
    public static String ABSOLUTE_ENCODER_NAME = "analog_turret_encoder";
    public static double ENCODER_CPR = 4096.0;
    public static double ENCODER_TO_TURRET_RATIO = 81.0 / 45.0;
    public static double QUAD_DIRECTION_SIGN = 1.0;
    public static double ABSOLUTE_DIRECTION_SIGN = 1.0;
    public static double ABSOLUTE_MAX_VOLTAGE = 3.255;
    public static double ABSOLUTE_TURRET_OFFSET_DEGREES = -117.0507;
    // Captured at Init. Runtime encoder faults fall back to positional servo aiming.
    public static boolean ENABLE_ENCODER_FALLBACK = true;
    public static double ENCODER_DISAGREEMENT_DEGREES = 8.0;
    public static double ENCODER_DISAGREEMENT_SECONDS = 0.25;
    public static double SERVO_CENTER_POSITION = 0.5;
    public static double SERVO_TRAVEL_DEGREES = 355.0;
    //    public static double MIN_ANGLE_DEGREES = -130.0;
//    public static double MAX_ANGLE_DEGREES = 130.0;
    public static double MIN_ANGLE_DEGREES = -90.0;
    public static double MAX_ANGLE_DEGREES = 90.0;
    public static double MIN_SERVO_POSITION = 0.0;
    public static double MAX_SERVO_POSITION = 1.0;
    // Initial mechanical calibration, also used in FIXED mode. Tracking learns a correction at center.
    public static double SERVO_ZERO_OFFSET_DEGREES = -2.690;
    // TOTAL separation: 2 degrees means left +1 degree and right -1 degree.
    public static double SERVO_DIFFERENTIAL_DEGREES = 3.0;
    // Front-facing zero: 0. Rear-facing zero: 180, matching last year's convention.
    public static double ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES = 180.0;
    public static double ROBOT_FRONT_RELATIVE_SIGN = 1.0;
    // Used only with CHASSIS_ONLY, including a turret mechanically locked at a known bearing.
    public static double CHASSIS_ONLY_SHOOTER_HEADING_DEGREES = 0.0;

    public static double STARTUP_CENTER_ANGLE_DEGREES = 0.0;
    public static double STARTUP_SETTLE_SECONDS = 2.0;
    public static double STARTUP_TIMEOUT_SECONDS = 6.0;
    public static double STARTUP_MAX_CENTER_ERROR_DEGREES = 20.0;
    public static double STARTUP_ANALOG_STABLE_SECONDS = 0.15;
    public static double STARTUP_ANALOG_SPREAD_DEGREES = 2.0;
    public static double HANDOFF_ANALOG_TOLERANCE_DEGREES = 5.0;
    public static double HANDOFF_CONFIRM_SECONDS = 0.15;
    public static double READY_TOLERANCE_DEGREES = 8.0;
    public static double READY_SPEED_DEGREES_PER_SECOND = 15.0;
    public static int READY_LOOPS_REQUIRED = 3;

    // These control settings and the fixed angle may be adjusted live in Panels.
    public static double RATE_LIMIT_DEGREES_PER_SECOND = 532.5;
    // User-selected trial: compensate the measured 1.5-inch forward pivot relative to wheelbase center.
    public static boolean ENABLE_PIVOT_COMPENSATION = true;
    public static boolean ENABLE_NEGATIVE_ANGLE_ASSIST = false;
    public static double NEGATIVE_ANGLE_ASSIST_GAIN = 0.25;
    public static double NEGATIVE_ANGLE_ASSIST_MAX_DEGREES = 1.0;
    public static boolean ENABLE_SETTLED_ERROR_ASSIST = true;
    public static double SETTLED_ASSIST_GAIN = 0.35;
    public static double SETTLED_ASSIST_MAX_DEGREES = 1.0;
    public static double SETTLED_ASSIST_DEADBAND_DEGREES = 0.75;
    public static double SETTLED_ASSIST_MAX_ENCODER_DISAGREEMENT_DEGREES = 3.0;
    public static double SETTLED_ASSIST_DWELL_SECONDS = 0.10;
    public static double OUTER_LOOP_KP = 0.43; // User-selected tracking trial.
    public static boolean ENABLE_FEEDBACK_SMOOTHING = false; // User rollback: direct P/I/assist feedback.
    public static double OUTER_LOOP_KD = 0.015;
    public static double FEEDBACK_DAMPING_MAX_DEGREES = 2.0;
    public static double FEEDBACK_VELOCITY_FILTER_SECONDS = 0.06;
    public static double FEEDBACK_TRIM_RATE_DEGREES_PER_SECOND = 40.0;
    public static double OUTER_LOOP_MAX_TRIM_DEGREES = 8.0;
    public static boolean ENABLE_INTEGRAL_TRIM = true;
    public static double OUTER_LOOP_KI = 0.15;
    public static double INTEGRAL_MAX_TRIM_DEGREES = 7.0; // Repeatable stationary bench trial; previous cap 4.0.
    public static double INTEGRAL_RESET_TARGET_DELTA_DEGREES = 5.0;
    public static double INTEGRAL_PAUSE_SECONDS = 0.30;
    public static double INTEGRAL_MAX_ENCODER_DISAGREEMENT_DEGREES = 2.0;
    public static double FIXED_ANGLE_DEGREES = 0.0;
    // Existing autonomous paths already turn the chassis to shoot. Hold a constant turret angle.
    public static double AUTONOMOUS_HOLD_ANGLE_DEGREES = 0.0;
    public static double UNREACHABLE_SWITCH_HYSTERESIS_DEGREES = 5.0;

    public static boolean ENABLE_PREDICTIVE_AIM = true;

    // Gentle starting values: bounded translation prediction, with rotation lead disabled.
    public static double TRANSLATION_LOOKAHEAD_SECONDS = 0.06;
    public static double ROTATION_LOOKAHEAD_SECONDS = 0.0;

    public static double MAX_TRANSLATION_LEAD_INCHES = 2.0;
    public static double MAX_ROTATION_LEAD_DEGREES = 2.0;
    public static double MAX_PREDICTIVE_CORRECTION_DEGREES = 3.0;
    public static double PREDICTIVE_CORRECTION_RATE_DEGREES_PER_SECOND = 30.0;

    // Time-based smoothing is consistent even when the control-loop period varies.
    public static double PREDICTIVE_VELOCITY_TAU_SECONDS = 0.06;
    public static double PREDICTIVE_ROTATION_TAU_SECONDS = 0.06;
    public static double PREDICTIVE_CORRECTION_TAU_SECONDS = 0.04;
    public static double TRANSLATION_DEADBAND_IPS = 2.0;
    public static double ROTATION_DEADBAND_DEG_PER_SEC = 3.0;

    private final TurretAimPrediction2026 prediction = new TurretAimPrediction2026();
    private boolean predictiveAimApplied;
    private double instantAimDegrees = Double.NaN, predictedAimDegrees = Double.NaN;

    private void resetPredictiveFilter() {
        prediction.reset();
        predictiveAimApplied = false;
        instantAimDegrees = predictedAimDegrees = Double.NaN;
    }

    private TurretController2026 controller;
    private TurretController2026.Config config;

    private TurretSubsystem2026() {}

    @Override
    public void initialize() {
        TurretController2026.Mode selected = java.util.Objects.requireNonNull(MODE, "Turret MODE must be set");
        initialize(ActiveOpMode.hardwareMap(), selected);
    }

    /** Independent tracking controller for the turret fixture, with no autonomous handoff. */
    public static TurretSubsystem2026 createBenchTurret(HardwareMap hardwareMap) {
        TurretSubsystem2026 bench = new TurretSubsystem2026();
        bench.initialize(hardwareMap, TurretController2026.Mode.TRACKING);
        bench.config.encoderFallbackEnabled = true;
        bench.config.allowStartupServoFallback = true;
        bench.config.benchControlsEnabled = true;
        if (bench.controller.getState() == TurretController2026.State.FAULT) {
            throw new IllegalArgumentException(bench.controller.getStatus());
        }
        return bench;
    }

    private void initialize(HardwareMap hardwareMap, TurretController2026.Mode selected) {
        if (!Double.isFinite(OUTER_LOOP_KI) || OUTER_LOOP_KI < 0
                || !Double.isFinite(INTEGRAL_MAX_TRIM_DEGREES) || INTEGRAL_MAX_TRIM_DEGREES < 0
                || !Double.isFinite(INTEGRAL_RESET_TARGET_DELTA_DEGREES) || INTEGRAL_RESET_TARGET_DELTA_DEGREES <= 0
                || !Double.isFinite(INTEGRAL_PAUSE_SECONDS) || INTEGRAL_PAUSE_SECONDS < 0
                || !Double.isFinite(INTEGRAL_MAX_ENCODER_DISAGREEMENT_DEGREES)
                || INTEGRAL_MAX_ENCODER_DISAGREEMENT_DEGREES <= 0)
            throw new IllegalArgumentException("Invalid turret integral trim settings");
        if (selected == TurretController2026.Mode.TRACKING
                && (!Double.isFinite(NEGATIVE_ANGLE_ASSIST_GAIN) || NEGATIVE_ANGLE_ASSIST_GAIN < 0
                || !Double.isFinite(NEGATIVE_ANGLE_ASSIST_MAX_DEGREES) || NEGATIVE_ANGLE_ASSIST_MAX_DEGREES < 0))
            throw new IllegalArgumentException("Invalid turret negative-angle assist settings");
        if (selected == TurretController2026.Mode.TRACKING
                && (!Double.isFinite(SETTLED_ASSIST_GAIN) || SETTLED_ASSIST_GAIN < 0
                || !Double.isFinite(SETTLED_ASSIST_MAX_DEGREES) || SETTLED_ASSIST_MAX_DEGREES < 0
                || !Double.isFinite(SETTLED_ASSIST_DEADBAND_DEGREES) || SETTLED_ASSIST_DEADBAND_DEGREES < 0
                || !Double.isFinite(SETTLED_ASSIST_MAX_ENCODER_DISAGREEMENT_DEGREES) || SETTLED_ASSIST_MAX_ENCODER_DISAGREEMENT_DEGREES <= 0
                || !Double.isFinite(SETTLED_ASSIST_DWELL_SECONDS) || SETTLED_ASSIST_DWELL_SECONDS < 0))
            throw new IllegalArgumentException("Invalid turret settled-error assist settings");
        resetPredictiveFilter();
        if (ENABLE_PREDICTIVE_AIM && selected == TurretController2026.Mode.TRACKING)
            predictionSettings().validate();
        config = configuration();
        TurretController2026.Hardware hardware = null;
        if (selected != TurretController2026.Mode.CHASSIS_ONLY) {
            // Required device lookups fail during Init. Servo writes are gated by the controller.
            Servo left = hardwareMap.get(Servo.class, LEFT_SERVO_NAME);
            Servo right = hardwareMap.get(Servo.class, RIGHT_SERVO_NAME);
            DcMotor encoder = selected == TurretController2026.Mode.TRACKING
                    ? hardwareMap.get(DcMotor.class, ENCODER_NAME) : null;
            AnalogInput absolute = selected == TurretController2026.Mode.TRACKING
                    ? hardwareMap.get(AnalogInput.class, ABSOLUTE_ENCODER_NAME) : null;
            hardware = new TurretController2026.Hardware() {
                private boolean directionsConfigured;
                public int encoderTicks() { return encoder.getCurrentPosition(); }
                public double absoluteVoltage() { return absolute.getVoltage(); }
                public void writeServos(double l, double r) {
                    if (!directionsConfigured) {
                        left.setDirection(Servo.Direction.FORWARD);
                        right.setDirection(Servo.Direction.FORWARD);
                        directionsConfigured = true;
                    }
                    left.setPosition(l);
                    right.setPosition(r);
                }
            };
        }
        controller = new TurretController2026(selected, config, hardware, now());
    }

    public void prepareTeleop() {
        GlobalRobotData.AutonomousReference reference = GlobalRobotData.peekAutonomousReference();
        prepareTeleop(reference == null ? null : reference.turret);
    }

    /** Passive verification; the complete reference is consumed by TeleOp after Play. */
    public void prepareTeleop(TurretController2026.Snapshot reference) {
        controller.restore(reference);
    }

    /** Practice restart reference; the same passive verification as the autonomous handoff. */
    public boolean restorePracticeReference(TurretController2026.Snapshot reference) {
        return controller.restore(reference);
    }

    public void prepareAutonomous() {
        controller.setAngleAssistAllowed(false);
        controller.setIntegralMotionAllowed(false);
        GlobalRobotData.shotSpotPoseHandoff = null;
        GlobalRobotData.endAutonTurret2026 = null;
        controller.start(now(), true); // Movement is allowed during autonomous Init.
    }

    public void startTeleop() { controller.setAngleAssistAllowed(true); controller.start(now(), false); }
    public void startBench() { controller.startBench(now()); }
    public void setBenchTuning(double differential, double zeroOffset) {
        controller.setBenchTuning(differential, zeroOffset);
    }
    public boolean captureBenchZero() { return controller.captureBenchZero(); }
    public boolean learnBenchServoZero() { return controller.learnBenchServoZero(); }
    public boolean setBenchEncoderTrim(boolean enabled) { return controller.setBenchEncoderTrim(enabled); }

    @Override
    public void periodic() {
        config.rateLimit = RATE_LIMIT_DEGREES_PER_SECOND;
        config.settledAssistEnabled = ENABLE_SETTLED_ERROR_ASSIST;
        config.settledAssistGain = SETTLED_ASSIST_GAIN;
        config.settledAssistMax = SETTLED_ASSIST_MAX_DEGREES;
        config.settledAssistDeadband = SETTLED_ASSIST_DEADBAND_DEGREES;
        config.settledAssistDisagreement = SETTLED_ASSIST_MAX_ENCODER_DISAGREEMENT_DEGREES;
        config.settledAssistDwellSeconds = SETTLED_ASSIST_DWELL_SECONDS;
        config.negativeAngleAssistEnabled = ENABLE_NEGATIVE_ANGLE_ASSIST;
        config.negativeAngleAssistGain = NEGATIVE_ANGLE_ASSIST_GAIN;
        config.negativeAngleAssistMax = NEGATIVE_ANGLE_ASSIST_MAX_DEGREES;
        config.outerKp = OUTER_LOOP_KP;
        config.feedbackSmoothingEnabled = ENABLE_FEEDBACK_SMOOTHING;
        config.feedbackKd = OUTER_LOOP_KD;
        config.feedbackDampingMax = FEEDBACK_DAMPING_MAX_DEGREES;
        config.feedbackVelocityFilterSeconds = FEEDBACK_VELOCITY_FILTER_SECONDS;
        config.feedbackTrimRate = FEEDBACK_TRIM_RATE_DEGREES_PER_SECOND;
        config.outerKi = ENABLE_INTEGRAL_TRIM ? OUTER_LOOP_KI : 0;
        config.maxIntegralTrim = INTEGRAL_MAX_TRIM_DEGREES;
        config.integralResetTargetDelta = INTEGRAL_RESET_TARGET_DELTA_DEGREES;
        config.integralPauseSeconds = INTEGRAL_PAUSE_SECONDS;
        config.integralEncoderDisagreementDegrees = INTEGRAL_MAX_ENCODER_DISAGREEMENT_DEGREES;
        config.maxTrim = OUTER_LOOP_MAX_TRIM_DEGREES;
        config.fixedAngle = FIXED_ANGLE_DEGREES;
        config.unreachableSwitchHysteresis = UNREACHABLE_SWITCH_HYSTERESIS_DEGREES;
        controller.update(now());
    }

    public static double pivotFieldX(double robotX, double heading) {
        double forward=ENABLE_PIVOT_COMPENSATION ? Constants.TURRET_PIVOT_FORWARD_OF_WHEELBASE_CENTER_INCHES : 0;
        return robotX+forward*Math.cos(heading)-(ENABLE_PIVOT_COMPENSATION?Constants.TURRET_PIVOT_LEFT_OF_CENTER_INCHES:0)*Math.sin(heading);
    }
    public static double pivotFieldY(double robotY, double heading) {
        double forward=ENABLE_PIVOT_COMPENSATION ? Constants.TURRET_PIVOT_FORWARD_OF_WHEELBASE_CENTER_INCHES : 0;
        return robotY+forward*Math.sin(heading)+(ENABLE_PIVOT_COMPENSATION?Constants.TURRET_PIVOT_LEFT_OF_CENTER_INCHES:0)*Math.cos(heading);
    }
    public static double fieldBearingRadians(double targetX,double targetY,double robotX,double robotY,double heading) {
        return Math.atan2(targetY-pivotFieldY(robotY,heading),targetX-pivotFieldX(robotX,heading));
    }

    public void aimAt(double targetX, double targetY, double robotX, double robotY, double heading) {
        double bearing = Math.toDegrees(fieldBearingRadians(targetX,targetY,robotX,robotY,heading));
        instantAimDegrees = predictedAimDegrees = relativeAimDegrees(bearing, heading);
        predictiveAimApplied = false;
        prediction.clearCorrection();
        controller.aim(bearing, Math.toDegrees(heading));
    }

    private double relativeAimDegrees(double bearingDegrees, double headingRadians) {
        double relative = (bearingDegrees - Math.toDegrees(headingRadians) + 180.0) % 360.0;
        if (relative < 0.0) relative += 360.0;
        double angle = config.robotRelativeSign * (relative - 180.0) + config.frontOffset;
        return ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    /** Cached diagnostics only. These do not read encoders or command hardware. */
    public boolean wasPredictiveAimApplied() { return predictiveAimApplied; }
    public double getInstantAimDegrees() { return instantAimDegrees; }
    public double getPredictedAimDegrees() { return predictedAimDegrees; }
    public double getTranslationLeadX() { return prediction.getTranslationLeadX(); }
    public double getTranslationLeadY() { return prediction.getTranslationLeadY(); }
    public double getRotationLeadDegrees() { return prediction.getRotationLeadDegrees(); }
    public double getFilteredVelocityX() { return prediction.getFilteredVelocityX(); }
    public double getFilteredVelocityY() { return prediction.getFilteredVelocityY(); }
    public double getFilteredRotationDegreesPerSecond() { return Math.toDegrees(prediction.getFilteredAngularVelocity()); }

    public boolean usesTurretAim() { return controller.getMode() == TurretController2026.Mode.TRACKING; }
    public void holdCommandedAngle() { controller.setTarget(controller.getCommandedAngle()); }
    /** TeleOp opts in only with finite, nearly stationary chassis observations. */
    public void setIntegralChassisMotion(double vx, double vy, double omegaRadians) {
        controller.setIntegralMotionAllowed(Double.isFinite(vx) && Double.isFinite(vy)
                && Double.isFinite(omegaRadians) && Math.hypot(vx, vy) <= 1
                && Math.abs(Math.toDegrees(omegaRadians)) <= 3);
    }
    public void stepTarget(double degrees) { controller.setTarget(controller.getTarget() + degrees); }
    public boolean canShoot() { return controller.canShoot(now()); }
    public double getAimErrorDegrees() { return controller.getTarget() - controller.getMeasuredAngle(); }
    public boolean isTargetReachable() { return controller.isTargetReachable(); }
    public double nearestReachableChassisHeadingRadians(double goalBearingRadians, double headingRadians,
                                                        double marginDegrees) {
        return Math.toRadians(controller.nearestReachableChassisHeading(
                Math.toDegrees(goalBearingRadians), Math.toDegrees(headingRadians), marginDegrees));
    }
    public boolean isAimAligned() {
        return canShoot() && controller.isTargetReachable() && controller.isAimReady()
                && Math.abs(controller.getTarget() - controller.getMeasuredAngle()) <= READY_TOLERANCE_DEGREES
                && Math.abs(controller.getVelocity()) <= READY_SPEED_DEGREES_PER_SECOND;
    }
    public double getChassisAimOffsetRadians() {
        return Math.toRadians(controller.getMode() == TurretController2026.Mode.FIXED
                ? controller.getFixedRobotRelativeHeading() : CHASSIS_ONLY_SHOOTER_HEADING_DEGREES);
    }

    /** Publishes the last coherent loop sample without reading hardware during Stop. */
    public void saveAutonomousHandoff() {
        GlobalRobotData.endAutonTurret2026 = controller.snapshot();
    }

    public void stop() { resetPredictiveFilter(); controller.stop(); } // No repositioning or PWM changes at Stop.

    /** Cached controller values only; no mapping, encoder reads, or servo commands. */
    public TurretController2026 getLoggingController() { return controller; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret mode", controller.getMode());
        telemetry.addData("Turret state", controller.getState());
        telemetry.addData("Turret status", controller.getStatus());
        if (controller.getMode() == TurretController2026.Mode.CHASSIS_ONLY) return;
        if (controller.getMode() == TurretController2026.Mode.TRACKING) {
            telemetry.addData("Turret analog phase (live)", "%.1f deg", controller.getRawDegrees());
            telemetry.addData("Expected phase at init center", "%.1f deg", controller.getExpectedCenterPhase());
            telemetry.addData("Turret analog stable time / spread", "%.2f s / %.2f deg",
                    controller.getStartupAnalogStableSeconds(), controller.getStartupAnalogSpreadDegrees());
            telemetry.addData("Turret handoff pending / error", "%s / %.2f deg",
                    controller.isHandoffPending(), controller.getHandoffCheckErrorDegrees());
        }
        if (controller.getMode() == TurretController2026.Mode.TRACKING
                && controller.getState() != TurretController2026.State.FAULT) {
            telemetry.addData("Turret quadrature ticks", controller.getCachedEncoderTicks());
        }
        telemetry.addData("Turret handoff restored", controller.isRestoredFromAutonomous());
        telemetry.addData("Turret angle / target", "%.1f / %.1f deg",
                controller.getMeasuredAngle(), controller.getTarget());
        telemetry.addData("Turret speed", "%.1f deg/s", controller.getVelocity());
        telemetry.addData("Turret servo zero offset", "%.2f deg", controller.getServoOffset());
        telemetry.addData("Turret servo L / R", "%.4f / %.4f",
                controller.getLeftPosition(), controller.getRightPosition());
        telemetry.addData("Turret aim reachable / settled", "%s / %s",
                controller.isTargetReachable(), controller.isAimReady());
        telemetry.addData("Turret permits shooting", canShoot());
        telemetry.addData("Turret filtered velocity X / Y", "%.2f / %.2f in/s",
                prediction.getFilteredVelocityX(), prediction.getFilteredVelocityY());
        telemetry.addData("Turret filtered rotation", "%.2f deg/s",
                Math.toDegrees(prediction.getFilteredAngularVelocity()));
        telemetry.addData("Turret settled assist / state", "%+.2f / %s",controller.getSettledAssistDegrees(),controller.getSettledAssistState());
        telemetry.addData("Turret negative-angle assist deg", controller.getAngleAssistDegrees());
        telemetry.addData("Turret prediction enabled / correction", "%s / %+.2f deg",
                ENABLE_PREDICTIVE_AIM, prediction.getCorrectionDegrees());
    }

    public void aimAtPredictive(
            double targetX,
            double targetY,
            double robotX,
            double robotY,
            double heading,
            double velocityX,
            double velocityY,
            double angularVelocity) {
        aimAtPredictive(targetX, targetY, robotX, robotY, heading,
                velocityX, velocityY, angularVelocity, now());
    }

    // Explicit monotonic sample time for deterministic adapter/logging checks.
    void aimAtPredictive(double targetX, double targetY, double robotX, double robotY,
                         double heading, double velocityX, double velocityY,
                         double angularVelocity, double sampleTimeSeconds) {
        if (!ENABLE_PREDICTIVE_AIM) {
            resetPredictiveFilter();
            aimAt(targetX, targetY, robotX, robotY, heading);
            return;
        }
        double pivotX=pivotFieldX(robotX,heading),pivotY=pivotFieldY(robotY,heading);
        double omega=Double.isFinite(angularVelocity)?angularVelocity:0;
        double pivotVelocityX=velocityX-omega*(pivotY-robotY);
        double pivotVelocityY=velocityY+omega*(pivotX-robotX);
        TurretAimPrediction2026.Aim aim = prediction.calculate(sampleTimeSeconds, targetX, targetY,
                pivotX, pivotY, heading, pivotVelocityX, pivotVelocityY, angularVelocity, predictionSettings());
        if (aim == null) {
            predictiveAimApplied = false;
            instantAimDegrees = predictedAimDegrees = Double.NaN;
            return; // Runtime invalid pose: retain the last target, never guess a bearing.
        }
        instantAimDegrees = relativeAimDegrees(aim.normalBearingDegrees, heading);
        predictiveAimApplied = true;
        double correction = aim.correctionDegrees;
        if (!controller.isBearingReachable(aim.normalBearingDegrees, aim.headingDegrees)
                || !controller.isBearingReachable(aim.normalBearingDegrees + correction, aim.headingDegrees)) {
            // Prediction may not push a reachable ordinary aim into the blind arc/travel limit.
            prediction.clearCorrection();
            predictiveAimApplied = false;
            correction = 0;
        }
        predictedAimDegrees = relativeAimDegrees(aim.normalBearingDegrees + correction, heading);
        controller.aim(aim.normalBearingDegrees + correction, aim.headingDegrees);
    }

    private static TurretAimPrediction2026.Settings predictionSettings() {
        TurretAimPrediction2026.Settings s = new TurretAimPrediction2026.Settings();
        s.translationSeconds = TRANSLATION_LOOKAHEAD_SECONDS;
        s.rotationSeconds = ROTATION_LOOKAHEAD_SECONDS;
        s.maxTranslationInches = MAX_TRANSLATION_LEAD_INCHES;
        s.maxRotationDegrees = MAX_ROTATION_LEAD_DEGREES;
        s.maxCorrectionDegrees = MAX_PREDICTIVE_CORRECTION_DEGREES;
        s.correctionRateDegreesPerSecond = PREDICTIVE_CORRECTION_RATE_DEGREES_PER_SECOND;
        s.velocityTauSeconds = PREDICTIVE_VELOCITY_TAU_SECONDS;
        s.rotationTauSeconds = PREDICTIVE_ROTATION_TAU_SECONDS;
        s.correctionTauSeconds = PREDICTIVE_CORRECTION_TAU_SECONDS;
        s.translationDeadbandIps = TRANSLATION_DEADBAND_IPS;
        s.rotationDeadbandDegreesPerSecond = ROTATION_DEADBAND_DEG_PER_SEC;
        return s;
    }

    private static TurretController2026.Config configuration() {
        TurretController2026.Config c = new TurretController2026.Config();
        c.hardwareKey = LEFT_SERVO_NAME + ":" + RIGHT_SERVO_NAME + ":" + ENCODER_NAME
                + ":" + ABSOLUTE_ENCODER_NAME;
        c.encoderCpr = ENCODER_CPR;
        c.encoderRatio = ENCODER_TO_TURRET_RATIO;
        c.quadSign = QUAD_DIRECTION_SIGN;
        c.absoluteSign = ABSOLUTE_DIRECTION_SIGN;
        c.absoluteMaxVoltage = ABSOLUTE_MAX_VOLTAGE;
        c.absoluteOffset = ABSOLUTE_TURRET_OFFSET_DEGREES;
        c.encoderFallbackEnabled = ENABLE_ENCODER_FALLBACK;
        c.encoderDisagreementDegrees = ENCODER_DISAGREEMENT_DEGREES;
        c.encoderDisagreementSeconds = ENCODER_DISAGREEMENT_SECONDS;
        c.servoCenter = SERVO_CENTER_POSITION;
        c.servoTravel = SERVO_TRAVEL_DEGREES;
        c.minAngle = MIN_ANGLE_DEGREES;
        c.maxAngle = MAX_ANGLE_DEGREES;
        c.minServo = MIN_SERVO_POSITION;
        c.maxServo = MAX_SERVO_POSITION;
        c.servoZeroOffset = SERVO_ZERO_OFFSET_DEGREES;
        c.differential = SERVO_DIFFERENTIAL_DEGREES;
        c.frontOffset = ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES;
        c.robotRelativeSign = ROBOT_FRONT_RELATIVE_SIGN;
        c.centerAngle = STARTUP_CENTER_ANGLE_DEGREES;
        c.settleSeconds = STARTUP_SETTLE_SECONDS;
        c.timeoutSeconds = STARTUP_TIMEOUT_SECONDS;
        c.maxCenterError = STARTUP_MAX_CENTER_ERROR_DEGREES;
        c.startupAnalogStableSeconds = STARTUP_ANALOG_STABLE_SECONDS;
        c.startupAnalogTolerance = STARTUP_ANALOG_SPREAD_DEGREES;
        c.handoffTolerance = HANDOFF_ANALOG_TOLERANCE_DEGREES;
        c.handoffConfirmSeconds = HANDOFF_CONFIRM_SECONDS;
        c.readyTolerance = READY_TOLERANCE_DEGREES;
        c.readySpeed = READY_SPEED_DEGREES_PER_SECOND;
        c.readyLoops = READY_LOOPS_REQUIRED;
        c.rateLimit = RATE_LIMIT_DEGREES_PER_SECOND;
        c.settledAssistEnabled = ENABLE_SETTLED_ERROR_ASSIST;
        c.settledAssistGain = SETTLED_ASSIST_GAIN;
        c.settledAssistMax = SETTLED_ASSIST_MAX_DEGREES;
        c.settledAssistDeadband = SETTLED_ASSIST_DEADBAND_DEGREES;
        c.settledAssistDisagreement = SETTLED_ASSIST_MAX_ENCODER_DISAGREEMENT_DEGREES;
        c.settledAssistDwellSeconds = SETTLED_ASSIST_DWELL_SECONDS;
        c.negativeAngleAssistEnabled = ENABLE_NEGATIVE_ANGLE_ASSIST;
        c.negativeAngleAssistGain = NEGATIVE_ANGLE_ASSIST_GAIN;
        c.negativeAngleAssistMax = NEGATIVE_ANGLE_ASSIST_MAX_DEGREES;
        c.outerKp = OUTER_LOOP_KP;
        c.feedbackSmoothingEnabled = ENABLE_FEEDBACK_SMOOTHING;
        c.feedbackKd = OUTER_LOOP_KD;
        c.feedbackDampingMax = FEEDBACK_DAMPING_MAX_DEGREES;
        c.feedbackVelocityFilterSeconds = FEEDBACK_VELOCITY_FILTER_SECONDS;
        c.feedbackTrimRate = FEEDBACK_TRIM_RATE_DEGREES_PER_SECOND;
        c.outerKi = ENABLE_INTEGRAL_TRIM ? OUTER_LOOP_KI : 0;
        c.maxIntegralTrim = INTEGRAL_MAX_TRIM_DEGREES;
        c.integralResetTargetDelta = INTEGRAL_RESET_TARGET_DELTA_DEGREES;
        c.integralPauseSeconds = INTEGRAL_PAUSE_SECONDS;
        c.integralEncoderDisagreementDegrees = INTEGRAL_MAX_ENCODER_DISAGREEMENT_DEGREES;
        c.maxTrim = OUTER_LOOP_MAX_TRIM_DEGREES;
        c.fixedAngle = FIXED_ANGLE_DEGREES;
        c.autonomousAngle = AUTONOMOUS_HOLD_ANGLE_DEGREES;
        c.unreachableSwitchHysteresis = UNREACHABLE_SWITCH_HYSTERESIS_DEGREES;
        c.validateFeedbackSmoothing();
        return c;
    }

    private static double now() { return System.nanoTime() / 1e9; }
}

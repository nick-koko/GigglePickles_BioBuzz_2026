package org.firstinspires.ftc.teamcode.logging;

import android.os.Environment;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotCalibrationTable2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.util.TurretController2026;
import java.io.File;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.text.SimpleDateFormat;
import java.util.*;

/** Read-only logging facade. Called on the OpMode thread; files belong to a worker thread. */
@Configurable
public final class RobotLogging2026 {
    public static boolean ENABLE_MATCH_LOG = true;
    public static boolean ENABLE_SHOT_DETAIL_LOG = true;
    public static double MATCH_SAMPLE_INTERVAL_MS = 50.0;
    // Zero records every observed OpMode loop, including pickup, spin-up and recovery.
    public static double DETAIL_SAMPLE_INTERVAL_MS = 0.0;
    public enum StorageMode { MEMORY_UNTIL_STOP, BACKGROUND_STREAMING }
    // Choose before Play. Detailed logging does not override this storage policy.
    public static StorageMode STORAGE_MODE = StorageMode.MEMORY_UNTIL_STOP;
    public static int MEMORY_MAX_ROWS = 40000;
    public static int WRITER_QUEUE_CAPACITY = 2048;
    public static double AUTO_MEMORY_ONLY_SECONDS = 35.0;
    public static double TELEOP_MEMORY_ONLY_SECONDS = 125.0;
    public static boolean ENABLE_LONG_PRACTICE_WRITES = true;
    public static double PRACTICE_CHECKPOINT_INTERVAL_SECONDS = 10.0;
    // Both switches must be true to permit early post-shot writes in a practice run.
    public static boolean PRACTICE_MODE = false;
    public static boolean ENABLE_POST_SHOT_PRACTICE_WRITES = false;
    public static double POST_SHOT_WRITE_DELAY_SECONDS = 1.0;
    public static String PROFILE_LABEL = "baseline";
    public static String RUN_NOTES = "";
    public static final String BUILD_ID = BuildConfig.LOG_BUILD_ID;
    public static final String GIT_REVISION = BuildConfig.LOG_GIT_REVISION;
    public static final String SOURCE_SHA256 = BuildConfig.LOG_SOURCE_SHA256;
    // Optional human-readable label; the build ID is always embedded automatically.
    public static String BUILD_LABEL = "unspecified";

    public static final String[] DETAIL_EXTRA_HEADER = ("shooter_sample_age_ms,shooter_loop_ms,"
            + "rpm_error,integral_accumulator,derivative_rpm_s,target_acceleration_rpm_s,"
            + "p_term,i_term,d_term,static_ff,velocity_ff,acceleration_ff,total_ff,"
            + "output_before_voltage_comp,voltage_comp_gain,controller_power_before_boost,"
            + "no_boost_output_same_loop,boost_requested_power_increase,boost_applied_power_difference,"
            + "output_before_slew,output_after_slew,slew_limited,saturated,shooter_current_a,"
            + "encoder_delta_motor_rpm,encoder_delta_flywheel_rpm,measured_motor_rpm,"
            + "minimum_power_override,boost_bypasses_slew,kP,kI,kD,kS,kV,kA,slew_per_s,"
            + "i_zone_rpm,integral_min,integral_max,encoder_ticks_per_motor_rev,motor_per_flywheel_ratio,"
            + "voltage_comp_enabled,voltage_comp_nominal_v,voltage_comp_min_gain,voltage_comp_max_gain,"
            + "voltage_comp_filter_tau_s,feed_duration_s,boost_enabled_for_sequence,boost_delay_s,"
            + "boost_duration_s,boost_minimum_power,boost_bypass_for_sequence,"
            + "intake_applied_control_mode,intake_velocity_command_rpm,transfer_velocity_command_rpm,"
            + "intake_power_command,transfer_power_command,intake_controller_power_readback,"
            + "transfer_controller_power_readback,intake_motor_rpm,transfer_motor_rpm,"
            + "intake_shaft_rpm,transfer_shaft_rpm,intake_forward_setting_rpm,transfer_forward_setting_rpm,"
            + "shoot_intake_setting_power,shoot_transfer_setting_power,intake_capacity_stop,"
            + "transfer_capacity_stop,tracking_enabled,simulated_storage_full,manual_motor_test,"
            + "gate_servo_command,gate_open_setting,gate_closed_setting,"
            + "beam_shooter_blocked,beam_middle_high_blocked,beam_middle_low_blocked,beam_entry_blocked,"
            + "beam_shooter_block_edges,beam_shooter_clear_edges,beam_middle_high_block_edges,"
            + "beam_middle_high_clear_edges,beam_middle_low_block_edges,beam_middle_low_clear_edges,"
            + "beam_entry_block_edges,beam_entry_clear_edges,turret_commanded_deg,turret_servo_left,"
            + "turret_servo_right,turret_servo_zero_offset_deg,turret_absolute_raw_deg,"
            + "turret_cached_quad_ticks,turret_calibrated,turret_status,flower_servo_command,"
            + "regression_rpm_per_in,regression_intercept,operator_rpm_trim,shot_table_enabled,"
            + "controller_target_rpm,startup_profile_enabled,asymmetric_slew_enabled,"
            + "startup_slew_up_per_s,startup_slew_down_per_s,running_slew_up_per_s,running_slew_down_per_s,"
            + "startup_entry_max_rpm,startup_exit_tolerance_rpm,startup_exit_max_slope_rpm_s,"
            + "startup_exit_stable_s,startup_timeout_s,active_slew_up_per_s,active_slew_down_per_s,"
            + "measured_acceleration_rpm_s,boost_profile_ramped_for_sequence,boost_start_power_for_sequence,"
            + "boost_end_power_for_sequence,boost_voltage_scaled_for_sequence,boost_nominal_v_for_sequence,"
            + "boost_taper_rpm_for_sequence,boost_floor_requested,controller_sample_override_floor,"
            + "boost_voltage_gain,boost_floor_voltage_scaled,boost_overspeed_multiplier,"
            + "boost_floor_effective,controller_sample_boost_bypass,intake_override_held,"
            + "intake_capacity_reached,sustained_beam_recovery_enabled,sustained_beam_confirm_s,"
            + "confirmed_beam_stack_count,ball_count_recovery_from,ball_count_recovery_to,"
            + "ball_count_recovery_beam_mask,beam_shooter_confirm_s,beam_middle_high_confirm_s,"
            + "beam_middle_low_confirm_s,beam_entry_confirm_s,"
            + "feeder_velocity_command_rpm,feeder_power_command,feeder_controller_power_readback,"
            + "feeder_motor_rpm,feeder_shaft_rpm,feeder_forward_setting_rpm,feeder_reverse_setting_rpm,"
            + "shoot_feeder_setting_power,feeder_stop_delay_setting_ms,feeder_active_stop_delay_ms,"
            + "feeder_beam_latched,feeder_stopped_for_beam,feeder_seat_elapsed_ms,"
            + "middle_high_clear_confirm_setting_s,upper_stack_confirm_setting_s,"
            + "moving_rpm_compensation_enabled,moving_rpm_lookahead_setting_s,moving_rpm_limit_setting,"
            + "turret_predictive_aim_applied,turret_instant_aim_deg,turret_predicted_aim_deg,"
            + "turret_translation_lead_x_in,turret_translation_lead_y_in,turret_rotation_lead_deg,"
            + "turret_predictive_velocity_x_in_s,turret_predictive_velocity_y_in_s,turret_predictive_omega_deg_s,"
            + "turret_startup_analog_stable_s,turret_startup_analog_spread_deg,"
            + "turret_handoff_pending,turret_handoff_check_error_deg,"
            + "shooter_pre_shot_rundown_power,turret_feedback_damping_deg").split(",");
    public static final String[] DETAIL_HEADER = concatenate(RobotLogFrame2026.HEADER, DETAIL_EXTRA_HEADER);

    private AsyncCsvWriter2026 writer;
    private LogWritePolicy2026 writePolicy;
    private StorageMode storageMode;
    private MatchLogRecorder2026 recorder;
    private ShotSequenceController2026 sequence;
    private long startNanos, lastSampleNanos, loop, nextConfigurationNanos;
    private double lastDetailMs = Double.NEGATIVE_INFINITY, previousCaptureMs, maxCaptureMs;
    private String session, opmode, phase, captureError = "";
    private String lastMatchConfiguration = "", lastDetailConfiguration = "";
    private boolean robotAvailable, started, detailPreviously, contextSet;
    private double aimX, aimY;
    private boolean aimRequested, fireRequested, firePermitted;
    private double rpmBeforeMovingCompensation, movingRpmCompensation, rpmAfterMovingCompensation;
    private int previousBeams = -1;
    private final int[] blockEdges = new int[4], clearEdges = new int[4];
    private RobotLogFrame2026 latest;
    private ShotExperimentLogContext2026 experimentContext;
    private final List<Class<?>> extraConfigurationTypes = new ArrayList<>();

    public void start(String opmode, String phase, ShotSequenceController2026 sequence,
                      boolean robotAvailable) {
        if (started) stop();
        this.opmode = opmode;
        this.phase = phase;
        this.sequence = sequence;
        this.robotAvailable = robotAvailable;
        storageMode = STORAGE_MODE == null ? StorageMode.MEMORY_UNTIL_STOP : STORAGE_MODE;
        writePolicy = new LogWritePolicy2026();
        startNanos = System.nanoTime();
        String date = new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US).format(new Date());
        session = date + "_" + opmode.replaceAll("[^A-Za-z0-9_-]", "_")
                + "_" + UUID.randomUUID().toString().substring(0, 8);
        writer = null;
        recorder = null;
        latest = null;
        lastSampleNanos = loop = nextConfigurationNanos = 0;
        lastDetailMs = Double.NEGATIVE_INFINITY;
        previousCaptureMs = maxCaptureMs = 0;
        previousBeams = -1;
        Arrays.fill(blockEdges, 0);
        Arrays.fill(clearEdges, 0);
        captureError = lastMatchConfiguration = lastDetailConfiguration = "";
        contextSet = detailPreviously = false;
        experimentContext = null;
        shotRpmReady = null;
        shotRpmGateReason = shotPermissionReason = "";
        heldShotRpm = Double.NaN;
        automaticMapRpm = automaticMapAimX = Double.NaN;
        shotTuningMode = null; selectedFeedPowers = null;
        rpmBeforeMovingCompensation = movingRpmCompensation = rpmAfterMovingCompensation = Double.NaN;
        started = true;
    }

    /** TeleOp passes the actual selected/calibrated aim point and input/interlock decisions. */
    public void setShotContext(double x, double y, boolean aim, boolean requested, boolean permitted) {
        contextSet = true;
        aimX = x; aimY = y;
        aimRequested = aim; fireRequested = requested; firePermitted = permitted;
    }

    private Boolean shotRpmReady;
    private String shotRpmGateReason = "", shotPermissionReason = "";
    private double heldShotRpm = Double.NaN;
    private double automaticMapRpm = Double.NaN, automaticMapAimX = Double.NaN;
    private Boolean shotTuningMode;
    private IntakeWithSensorsSubsystem2026.ShotFeedPowers selectedFeedPowers;
    /** References are calculated before manual overrides; feed profile is the selected volley snapshot. */
    public void setShotTuningContext(double rpm, double aimX, boolean tuning,
            IntakeWithSensorsSubsystem2026.ShotFeedPowers powers) {
        automaticMapRpm = rpm; automaticMapAimX = aimX; shotTuningMode = tuning; selectedFeedPowers = powers;
    }
    public void setHeldShotRpm(double rpm) { heldShotRpm = rpm; }
    public void setShotGateDiagnostics(String rpmReason, String permissionReason) {
        shotRpmGateReason = rpmReason; shotPermissionReason = permissionReason;
    }
    public void setShotRpmReady(boolean ready) { shotRpmReady = ready; }
    public void setExperimentContext(ShotExperimentLogContext2026 context) { experimentContext=context; }
    /** Records the actual values computed by TeleOp, rather than recalculating from later samples. */
    public void setMovingRpmContext(double before, double compensation, double after) {
        rpmBeforeMovingCompensation = before;
        movingRpmCompensation = compensation;
        rpmAfterMovingCompensation = after;
    }
    public void registerConfigurationClass(Class<?> type) {
        if(!extraConfigurationTypes.contains(type))extraConfigurationTypes.add(type);
    }
    /** Call immediately after update(), so this event uses that loop's fresh context/time. */
    public void event(String event,String note) {
        if(started && ENABLE_MATCH_LOG && recorder!=null && latest!=null && captureError.isEmpty())
            recorder.event(latest,event,note);
    }

    public void update(Pose pose, Follower follower, String stage, String plan, String rpmSource) {
        if (!started || !captureError.isEmpty()) return;
        long begin = System.nanoTime();
        try {
            RobotLogFrame2026 frame = capture(pose, follower, stage, plan, rpmSource, begin);
            latest = frame;
            if (writer == null && (ENABLE_MATCH_LOG || ENABLE_SHOT_DETAIL_LOG)) {
                File root = new File(Environment.getExternalStorageDirectory(), "FIRST/logs2026");
                writer = new AsyncCsvWriter2026(new File(root, session), RobotLogFrame2026.HEADER,
                        DETAIL_HEADER, storageMode == StorageMode.MEMORY_UNTIL_STOP
                                ? MEMORY_MAX_ROWS : WRITER_QUEUE_CAPACITY,
                        storageMode == StorageMode.MEMORY_UNTIL_STOP);
                recorder = new MatchLogRecorder2026(writer::write);
                if (ENABLE_MATCH_LOG) recorder.event(frame, "SESSION_START", RUN_NOTES);
            }
            if (writer == null) return;
            recorder.update(frame, ENABLE_MATCH_LOG, finiteInterval(MATCH_SAMPLE_INTERVAL_MS, 50));
            if (ENABLE_MATCH_LOG && detailPreviously != ENABLE_SHOT_DETAIL_LOG)
                recorder.event(frame, "DETAIL_LOG", ENABLE_SHOT_DETAIL_LOG ? "ENABLED" : "DISABLED");
            detailPreviously = ENABLE_SHOT_DETAIL_LOG;
            if (!ENABLE_MATCH_LOG) lastMatchConfiguration = "";
            if (!ENABLE_SHOT_DETAIL_LOG) lastDetailConfiguration = "";
            if ((ENABLE_MATCH_LOG || ENABLE_SHOT_DETAIL_LOG)
                    && (begin >= nextConfigurationNanos
                    || (ENABLE_MATCH_LOG && lastMatchConfiguration.isEmpty())
                    || (ENABLE_SHOT_DETAIL_LOG && lastDetailConfiguration.isEmpty()))) {
                String configuration = configuration();
                if (ENABLE_MATCH_LOG && !configuration.equals(lastMatchConfiguration)) {
                    recorder.event(frame, "CONFIG", configuration);
                    lastMatchConfiguration = configuration;
                }
                if (ENABLE_SHOT_DETAIL_LOG && !configuration.equals(lastDetailConfiguration)) {
                    // Metadata has common context but blank detailed measurements. No extra
                    // motor reads, and no stale detail values presented as a fresh sample.
                    Object[] metadata = Arrays.copyOf(frame.values("CONFIG", configuration), DETAIL_HEADER.length);
                    if (writer.write(true, metadata)) lastDetailConfiguration = configuration;
                }
                nextConfigurationNanos = begin + 1_000_000_000L;
            }
            if (ENABLE_SHOT_DETAIL_LOG && frame.timeMs - lastDetailMs
                    >= finiteInterval(DETAIL_SAMPLE_INTERVAL_MS, 0)) {
                Object[] basic = frame.values("DETAIL", "");
                Object[] extra = detailValues(begin);
                Object[] row = Arrays.copyOf(basic, basic.length + extra.length);
                System.arraycopy(extra, 0, row, basic.length, extra.length);
                writer.write(true, row);
                lastDetailMs = frame.timeMs;
            }
            if (storageMode == StorageMode.MEMORY_UNTIL_STOP) {
                double protectedSeconds = "AUTO".equals(phase)
                        ? finiteInterval(AUTO_MEMORY_ONLY_SECONDS, 35)
                        : finiteInterval(TELEOP_MEMORY_ONLY_SECONDS, 125);
                String reason = writePolicy.update(frame.timeMs / 1000, frame.sequenceActive,
                        protectedSeconds, ENABLE_LONG_PRACTICE_WRITES, PRACTICE_CHECKPOINT_INTERVAL_SECONDS,
                        PRACTICE_MODE, ENABLE_POST_SHOT_PRACTICE_WRITES, ENABLE_SHOT_DETAIL_LOG,
                        POST_SHOT_WRITE_DELAY_SECONDS);
                if (!reason.isEmpty() && writer.getQueueSize() > 0) {
                    if (ENABLE_MATCH_LOG) recorder.event(frame, "CHECKPOINT", reason);
                    writer.checkpoint();
                }
            }
        } catch (RuntimeException exception) {
            // A logging failure must never stop the match or command an actuator.
            captureError = exception.toString();
            if (writer != null) writer.close();
        } finally {
            previousCaptureMs = (System.nanoTime() - begin) / 1e6;
            maxCaptureMs = Math.max(maxCaptureMs, previousCaptureMs);
        }
    }

    private RobotLogFrame2026 capture(Pose pose, Follower follower, String stage, String plan,
                                      String rpmSource, long now) {
        RobotLogFrame2026 f = new RobotLogFrame2026();
        f.session = session; f.opmode = opmode; f.phase = phase; f.profile = PROFILE_LABEL;
        f.buildId = BUILD_ID;
        f.timeMs = (now - startNanos) / 1e6; f.epochMs = System.currentTimeMillis();
        f.periodMs = lastSampleNanos == 0 ? Double.NaN : (now - lastSampleNanos) / 1e6;
        lastSampleNanos = now; f.loop = ++loop; f.previousCaptureMs = previousCaptureMs;
        f.stage = stage; f.plan = plan; f.rpmSource = rpmSource;
        if(experimentContext!=null)experimentContext.copyTo(f);
        if (pose != null) { f.x = pose.getX(); f.y = pose.getY(); f.heading = Math.toDegrees(pose.getHeading()); }
        if (follower != null) {
            f.vx = follower.getVelocity().getXComponent();
            f.vy = follower.getVelocity().getYComponent();
            f.omega = Math.toDegrees(follower.getPoseTracker().getAngularVelocity());
            f.busy = follower.isBusy();
            if (follower.getCurrentPath() != null) {
                f.pathIndex = follower.getCurrentPathNumber(); f.pathT = follower.getCurrentTValue();
                f.pathHeading = Math.toDegrees(follower.getClosestPointHeadingGoal());
            }
        }
        if (contextSet) {
            f.targetX = aimX; f.targetY = aimY; f.aimRequested = aimRequested;
            f.fireRequested = fireRequested; f.firePermitted = firePermitted;
        } else if (pose != null) {
            // Reference goal for distance calculations, not a claim that auto turret aiming is active.
            f.targetX = Pickles2026Teleop.SHOOT_TARGET_X;
            f.targetY = pose.getY() > Pickles2026Teleop.SHOOT_TARGET_Y_SPLIT
                    ? Pickles2026Teleop.SHOOT_TARGET_Y_ABOVE_SPLIT : Pickles2026Teleop.SHOOT_TARGET_Y;
        }
        IntakeWithSensorsSubsystem2026 i = IntakeWithSensorsSubsystem2026.INSTANCE;
        ShooterSubsystem2026 s = ShooterSubsystem2026.INSTANCE;
        f.ballCount = i.getBallCount(); f.beams = i.getCachedBeamMask();
        f.intakeCapacityOverride = i.isIntakeCapacityOverrideActive();
        f.ballCountRecoveryEvents = i.getBallCountRecoveryEvents();
        f.occupied = (i.isShooterPositionOccupied() ? 1 : 0) | (i.isMiddleHighPositionOccupied() ? 2 : 0)
                | (i.isMiddleLowPositionOccupied() ? 4 : 0) | (i.isIntakeEntryPositionOccupied() ? 8 : 0);
        f.beamAgeMs = ageMs(now, i.getBeamSampleNanos());
        for (int bit = 0; bit < 4; bit++) if (previousBeams >= 0 && ((previousBeams ^ f.beams) & (1 << bit)) != 0) {
            if ((f.beams & (1 << bit)) != 0) blockEdges[bit]++; else clearEdges[bit]++;
        }
        previousBeams = f.beams;
        f.feeding = i.isFeedingToShooter();
        f.sequenceId = sequence.getSequenceCount(); f.sequenceActive = sequence.isActive();
        f.sequenceElapsed = sequence.getElapsedSeconds();
        f.sequenceStartMs = sequence.getSequenceStartNanos() == 0 ? Double.NaN
                : (sequence.getSequenceStartNanos() - startNanos) / 1e6;
        f.sequencePhase = sequence.getPhase();
        f.gateOpenCommandMs = sequence.getGateOpenCommandNanos() == 0 ? Double.NaN
                : (sequence.getGateOpenCommandNanos() - startNanos) / 1e6;
        f.feedStartMs = sequence.getFeedStartNanos() == 0 ? Double.NaN
                : (sequence.getFeedStartNanos() - startNanos) / 1e6;
        f.gateDelaySeconds = sequence.getActiveGateOpenDelaySeconds();
        f.gateWaitSeconds = sequence.getGateWaitElapsedSeconds();
        f.middleHighEdgeArmed = i.isMiddleHighEdgeArmed();
        f.middleHighClearSeconds = i.getMiddleHighClearSeconds();
        f.upperOverlapSeconds = i.getUpperOverlapSeconds();
        f.recoveryDecision = i.getRecoveryDecision();
        f.recoveryReason = i.getLastRecoveryReason();
        f.automaticMapRpm = automaticMapRpm; f.automaticMapAimX = automaticMapAimX;
        f.shotTuningMode = shotTuningMode;
        if (selectedFeedPowers != null) {
            f.selectedIntakePower = selectedFeedPowers.intake;
            f.selectedTransferPower = selectedFeedPowers.transfer;
            f.selectedFeederPower = selectedFeedPowers.feeder;
        }
        f.appliedIntakePower = i.getAppliedIntakePower();
        f.appliedTransferPower = i.getAppliedTransferPower();
        f.appliedFeederPower = i.getAppliedFeederPower();
        f.intakeControlMode = i.getAppliedControlMode();
        f.rpmBeforeMovingCompensation = rpmBeforeMovingCompensation;
        f.movingRpmCompensation = movingRpmCompensation;
        f.rpmAfterMovingCompensation = rpmAfterMovingCompensation;
        f.startBallCount = sequence.getStartBallCount(); f.startBeams = sequence.getStartBeamMask();
        f.endReason = sequence.getEndReason();
        if (!contextSet) f.fireRequested = f.sequenceActive;
        f.shooterEnabled = s.isEnabled(); f.targetRpm = s.getTargetFlywheelRpm();
        f.shotRpmReady = shotRpmReady;
        f.shotRpmGateReason = shotRpmGateReason;
        f.shotPermissionReason = shotPermissionReason;
        f.shooterRecoveryAssistPower = s.getRecoveryAssistPower();
        f.shooterPowerRequest = s.getOutputBeforeSlew();
        f.shooterSlewLimited = s.wasSlewLimited();
        f.shooterActiveSlewUp = s.getActiveSlewUpPerSecond();
        f.shotRpmHeld = Double.isFinite(heldShotRpm);
        f.heldShotRpm = heldShotRpm;
        f.shooterFeedingLoadSupportPower = s.getFeedingLoadSupportPower();
        f.shooterPowerProfile = s.getPowerProfileState();
        f.shooterStartupElapsed = s.getStartupElapsedSeconds();
        f.shooterStartupExitReason = s.getStartupExitReason();
        f.measuredRpm = s.getMeasuredFlywheelRpm(); f.rawV = s.getBatteryVoltageRaw();
        f.filteredV = s.getBatteryVoltageFiltered(); f.boostRequested = sequence.isBoostActive();
        f.boostApplied = s.isMinimumPowerOverrideActive(); f.appliedPower = s.getAppliedPower();
        f.fullGateBackoffElapsed=i.getFullGateBackoffElapsedSeconds();
        f.fullGateBackoffCommandRpm=i.getFullGateBackoffCommandRpm();
        f.fullGateBackoffActive=i.isFullGateBackoffActive();
        f.fullGateBackoffState=i.getFullGateBackoffState();
        f.gatePreopenedFull=i.isGatePreopenedForFullInventory();
        f.intakeMode = i.getIntakeMode().name(); f.jamReverse = i.isJamReversing();
        if (robotAvailable) {
            f.flower = FlowerIntakeSubsystem2026.INSTANCE.getPosition().name();
            TurretController2026 t = TurretSubsystem2026.INSTANCE.getLoggingController();
            if (t != null) {
                f.turretMode = t.getMode().name();
                f.turretState = t.isServoOnlyFallback()
                        && t.getState() == TurretController2026.State.READY
                        ? "SERVO_ONLY" : t.getState().name();
                if (t.getMode() == TurretController2026.Mode.CHASSIS_ONLY) {
                    f.turretRelative = TurretSubsystem2026.CHASSIS_ONLY_SHOOTER_HEADING_DEGREES;
                } else {
                    f.turretMeasured = t.getMode() == TurretController2026.Mode.TRACKING && t.isCalibrated()
                            ? t.getMeasuredAngle() : Double.NaN;
                    f.turretTarget = t.getTarget(); f.turretVelocity = t.getVelocity();
                    double angle = t.getMode() == TurretController2026.Mode.FIXED ? t.getCommandedAngle() : f.turretMeasured;
                    f.turretRelative = (angle - TurretSubsystem2026.ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES)
                            / TurretSubsystem2026.ROBOT_FRONT_RELATIVE_SIGN;
                }
                f.turretReady = t.isAimReady(); f.turretReachable = t.isTargetReachable();
                copyTurretDiagnostics(f, t);
            }
        }
        if (writer != null) {
            f.droppedMatch = writer.getDroppedMatch(); f.droppedDetail = writer.getDroppedDetail();
            f.queueRows = writer.getQueueSize();
        }
        return f;
    }

    /** Copies cached controller observations; usable in basic and detailed logs without extra I/O. */
    static void copyTurretDiagnostics(RobotLogFrame2026 f, TurretController2026 t) {
        if (t.getMode() == TurretController2026.Mode.CHASSIS_ONLY) return;
        f.turretLeftCommand = t.getLeftPosition();
        f.turretRightCommand = t.getRightPosition();
        f.turretSettledAssist = t.getSettledAssistDegrees();
        f.turretCommonError = t.getSettledCommonErrorDegrees();
        f.turretSettledAssistState = t.getSettledAssistState();
        f.turretAngleAssist = t.getAngleAssistDegrees();
        f.turretFeedbackTrim = t.getAppliedFeedbackTrimDegrees();
        f.turretTrimLimited = t.isFeedbackTrimLimited();
        f.turretFeedbackError = t.getFeedbackErrorDegrees();
        f.turretLearnedServoZero = t.getServoOffset();
        f.turretIntegralTrim = t.getIntegralTrimDegrees();
        f.turretIntegralState = t.getIntegralState();
        f.turretIntegralResetReason = t.getIntegralResetReason();
        f.turretIntegralResetCount = t.getIntegralResetCount();
        f.turretCalibrationSummary = t.getCalibrationSummary();
        f.turretSignedEncoderDisagreement = t.getSignedEncoderDisagreementDegrees();
        if (t.getMode() == TurretController2026.Mode.TRACKING) {
            f.turretRawQuadTicks = t.getCachedEncoderTicks();
            f.turretAnalogPhase = t.getRawDegrees();
            f.turretAnalogVoltage = t.getRawVoltage();
            f.turretEncoderDisagreement = t.getEncoderDisagreementDegrees();
        }
    }

    private Object[] detailValues(long now) {
        ShooterSubsystem2026 s = ShooterSubsystem2026.INSTANCE;
        IntakeWithSensorsSubsystem2026 i = IntakeWithSensorsSubsystem2026.INSTANCE;
        TurretController2026 t = robotAvailable ? TurretSubsystem2026.INSTANCE.getLoggingController() : null;
        if (t != null && t.getMode() == TurretController2026.Mode.CHASSIS_ONLY) t = null;
        // Velocity getters are sampled ONCE each, only when the detail stream is due.
        double intakeRpm = i.getMeasuredIntakeMotorRpm(), transferRpm = i.getMeasuredTransferMotorRpm();
        double feederRpm = i.getMeasuredFeederMotorRpm();
        int b = i.getCachedBeamMask();
        return new Object[]{ageMs(now, s.getControlSampleNanos()), s.getLoopDtSeconds() * 1000,
                s.getErrorRpm(), s.getIntegralAccumulator(), s.getDerivativeRpmPerSecond(),
                s.getTargetAccelerationRpmPerSecond(), s.getPTerm(), s.getITerm(), s.getDTerm(),
                s.getStaticFeedforward(), s.getVelocityFeedforward(), s.getAccelerationFeedforward(),
                s.getFeedforward(), s.getOutputBeforeVoltageComp(), s.getVoltageCompGain(),
                s.getControllerOutputBeforeBoost(), s.getOutputWithoutBoostThisLoop(),
                s.getBoostRequestedPowerIncrease(), s.getBoostAppliedPowerDifference(),
                s.getOutputBeforeSlew(), s.getOutputAfterSlew(), s.wasSlewLimited(), s.isCommandSaturated(),
                s.getMotorCurrentAmps(), s.getEncoderDeltaMotorRpm(), s.getEncoderDeltaFlywheelRpm(),
                s.getMeasuredMotorRpm(), s.getMinimumPowerOverride(), s.isPowerOverrideBypassingSlew(),
                ShooterSubsystem2026.kP, ShooterSubsystem2026.kI, ShooterSubsystem2026.kD,
                ShooterSubsystem2026.kS, ShooterSubsystem2026.kV, ShooterSubsystem2026.kA,
                ShooterSubsystem2026.SLEW_PER_SECOND, ShooterSubsystem2026.I_ZONE_RPM,
                ShooterSubsystem2026.INTEGRAL_MIN, ShooterSubsystem2026.INTEGRAL_MAX,
                ShooterSubsystem2026.ENCODER_TICKS_PER_MOTOR_REV, ShooterSubsystem2026.MOTOR_RPM_PER_FLYWHEEL_RPM,
                ShooterSubsystem2026.ENABLE_VOLTAGE_COMPENSATION, ShooterSubsystem2026.VOLTAGE_COMP_NOMINAL_V,
                ShooterSubsystem2026.VOLTAGE_COMP_MIN_GAIN, ShooterSubsystem2026.VOLTAGE_COMP_MAX_GAIN,
                ShooterSubsystem2026.VOLTAGE_COMP_FILTER_TAU_SEC, sequence.getActiveFeedSeconds(),
                sequence.isActiveBoostEnabled(), sequence.getActiveBoostDelaySeconds(),
                sequence.getActiveBoostDurationSeconds(), sequence.getActiveBoostMinimumPower(),
                sequence.isActiveBoostBypassingSlew(), i.getAppliedControlMode(),
                "POWER".equals(i.getAppliedControlMode()) ? Double.NaN : i.getAppliedIntakeRpm(),
                "POWER".equals(i.getAppliedControlMode()) ? Double.NaN : i.getAppliedTransferRpm(),
                "POWER".equals(i.getAppliedControlMode()) ? i.getAppliedIntakePower() : Double.NaN,
                "POWER".equals(i.getAppliedControlMode()) ? i.getAppliedTransferPower() : Double.NaN,
                i.getIntakeControllerPowerReadback(), i.getTransferControllerPowerReadback(), intakeRpm,
                transferRpm, intakeRpm / i.getShaftReduction(), transferRpm / i.getShaftReduction(),
                IntakeWithSensorsSubsystem2026.INTAKE_FORWARD_RPM, IntakeWithSensorsSubsystem2026.TRANSFER_FORWARD_RPM,
                IntakeWithSensorsSubsystem2026.SHOOT_INTAKE_POWER, IntakeWithSensorsSubsystem2026.SHOOT_TRANSFER_POWER,
                i.isIntakeStoppedForCapacity(), i.isTransferStoppedForCapacity(),
                IntakeWithSensorsSubsystem2026.ENABLE_BALL_TRACKING, i.isUpperStorageFullSimulated(),
                i.getManualMotorTestMode().name(), i.getGatePosition(), IntakeWithSensorsSubsystem2026.GATE_OPEN_POSITION,
                IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION, (b & 1) != 0, (b & 2) != 0,
                (b & 4) != 0, (b & 8) != 0, blockEdges[0], clearEdges[0], blockEdges[1], clearEdges[1],
                blockEdges[2], clearEdges[2], blockEdges[3], clearEdges[3],
                t == null ? Double.NaN : t.getCommandedAngle(), t == null ? Double.NaN : t.getLeftPosition(),
                t == null ? Double.NaN : t.getRightPosition(), t == null ? Double.NaN : t.getServoOffset(),
                t == null ? Double.NaN : t.getRawDegrees(), t == null ? null : t.getCachedEncoderTicks(),
                t != null && t.isCalibrated(), t == null ? "UNAVAILABLE" : t.getStatus(),
                robotAvailable ? FlowerIntakeSubsystem2026.INSTANCE.getServoPosition() : Double.NaN,
                Pickles2026Teleop.REGRESSION_RPM_PER_INCH, Pickles2026Teleop.REGRESSION_RPM_INTERCEPT,
                Pickles2026Teleop.SHOOTER_RPM_TRIM, Pickles2026Teleop.USE_SHOT_TABLE,
                s.getControllerTargetFlywheelRpm(), ShooterSubsystem2026.ENABLE_STARTUP_PROFILE,
                ShooterSubsystem2026.ENABLE_ASYMMETRIC_SLEW,
                ShooterSubsystem2026.STARTUP_SLEW_UP_PER_SECOND, ShooterSubsystem2026.STARTUP_SLEW_DOWN_PER_SECOND,
                ShooterSubsystem2026.RUNNING_SLEW_UP_PER_SECOND, ShooterSubsystem2026.RUNNING_SLEW_DOWN_PER_SECOND,
                ShooterSubsystem2026.STARTUP_ENTRY_MAX_RPM, ShooterSubsystem2026.STARTUP_EXIT_TOLERANCE_RPM,
                ShooterSubsystem2026.STARTUP_EXIT_MAX_SLOPE_RPM_PER_SECOND,
                ShooterSubsystem2026.STARTUP_EXIT_STABLE_SECONDS, ShooterSubsystem2026.STARTUP_MAX_SECONDS,
                s.getActiveSlewUpPerSecond(), s.getActiveSlewDownPerSecond(), s.getMeasuredAccelerationRpmPerSecond(),
                sequence.isActiveRampedBoost(), sequence.getActiveBoostStartPower(), sequence.getActiveBoostEndPower(),
                sequence.isActiveBoostVoltageScaling(), sequence.getActiveBoostNominalV(), sequence.getActiveBoostTaperRpm(),
                sequence.getRequestedBoostFloor(), s.getSampleOverrideFloor(), s.getBoostVoltageGain(),
                s.getBoostScaledFloor(), s.getBoostOverspeedMultiplier(), s.getBoostEffectiveFloor(), s.didBoostBypassSlew(),
                i.isIntakeCapacityOverrideHeld(), i.isIntakeCapacityReached(),
                IntakeWithSensorsSubsystem2026.ENABLE_SUSTAINED_BEAM_RECOVERY,
                IntakeWithSensorsSubsystem2026.SUSTAINED_BEAM_CONFIRM_SECONDS,
                i.getConfirmedBeamStackCount(), i.getLastRecoveryFrom(), i.getLastRecoveryTo(), i.getLastRecoveryBeamMask(),
                i.getBeamBlockedSeconds(0), i.getBeamBlockedSeconds(1), i.getBeamBlockedSeconds(2), i.getBeamBlockedSeconds(3),
                "POWER".equals(i.getAppliedControlMode()) ? Double.NaN : i.getAppliedFeederRpm(),
                "POWER".equals(i.getAppliedControlMode()) ? i.getAppliedFeederPower() : Double.NaN,
                i.getFeederControllerPowerReadback(), feederRpm, feederRpm / i.getShaftReduction(),
                IntakeWithSensorsSubsystem2026.FEEDER_FORWARD_RPM, IntakeWithSensorsSubsystem2026.FEEDER_REVERSE_RPM,
                IntakeWithSensorsSubsystem2026.SHOOT_FEEDER_POWER, IntakeWithSensorsSubsystem2026.FEEDER_STOP_DELAY_MS,
                i.getActiveFeederStopDelayMs(), i.isFeederBeamLatched(), i.isFeederStoppedForBeam(), i.getFeederSeatElapsedMs(),
                IntakeWithSensorsSubsystem2026.MIDDLE_HIGH_CLEAR_CONFIRM_SECONDS,
                IntakeWithSensorsSubsystem2026.UPPER_STACK_CONFIRM_SECONDS,
                Pickles2026Teleop.ENABLE_MOVING_SHOT_COMPENSATION, Pickles2026Teleop.SHOOTER_LOOKAHEAD_SECONDS,
                Pickles2026Teleop.MAX_MOVING_RPM_COMPENSATION,
                t != null && TurretSubsystem2026.INSTANCE.wasPredictiveAimApplied(),
                t == null ? Double.NaN : TurretSubsystem2026.INSTANCE.getInstantAimDegrees(),
                t == null ? Double.NaN : TurretSubsystem2026.INSTANCE.getPredictedAimDegrees(),
                t == null ? Double.NaN : TurretSubsystem2026.INSTANCE.getTranslationLeadX(),
                t == null ? Double.NaN : TurretSubsystem2026.INSTANCE.getTranslationLeadY(),
                t == null ? Double.NaN : TurretSubsystem2026.INSTANCE.getRotationLeadDegrees(),
                t == null ? Double.NaN : TurretSubsystem2026.INSTANCE.getFilteredVelocityX(),
                t == null ? Double.NaN : TurretSubsystem2026.INSTANCE.getFilteredVelocityY(),
                t == null ? Double.NaN : TurretSubsystem2026.INSTANCE.getFilteredRotationDegreesPerSecond(),
                t == null ? Double.NaN : t.getStartupAnalogStableSeconds(),
                t == null ? Double.NaN : t.getStartupAnalogSpreadDegrees(),
                t != null && t.isHandoffPending(),
                t == null ? Double.NaN : t.getHandoffCheckErrorDegrees(),
                s.getPreShotRundownPower(),
                t == null ? Double.NaN : t.getFeedbackDampingDegrees()};
    }

    public void addTelemetry(Telemetry telemetry) {
        if (sequence != null) telemetry.addData("Feed cutoff / passes / end", "%s / %d of 4 / %s",
                sequence.isActiveShotPassLimitEnabled() ? "4 PASSES + TIMER" : "TIMER",
                sequence.getDetectedShotPasses(), sequence.getEndReason());
        IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
        telemetry.addData("Intake capacity override", intake.isIntakeCapacityOverrideActive());
        telemetry.addData("Beam stack / count recoveries", "%d / %d",
                intake.getConfirmedBeamStackCount(), intake.getBallCountRecoveryEvents());
        ShooterSubsystem2026 shooter = ShooterSubsystem2026.INSTANCE;
        telemetry.addData("Shooter profile / up / down", "%s / %.2f / %.2f power/s",
                shooter.getPowerProfileState(), shooter.getActiveSlewUpPerSecond(), shooter.getActiveSlewDownPerSecond());
        telemetry.addData("Shooter startup elapsed / exit", "%.2f s / %s",
                shooter.getStartupElapsedSeconds(), shooter.getStartupExitReason());
        telemetry.addData("Boost floor unscaled / scaled / effective", "%.3f / %.3f / %.3f",
                shooter.getSampleOverrideFloor(), shooter.getBoostScaledFloor(), shooter.getBoostEffectiveFloor());
        String error = !captureError.isEmpty() ? captureError : writer == null ? "" : writer.getError();
        telemetry.addData("Logging", !error.isEmpty() ? "ERROR: " + error
                : "match=" + ENABLE_MATCH_LOG + " detail=" + ENABLE_SHOT_DETAIL_LOG);
        telemetry.addData("Log capture last/max ms", "%.2f / %.2f", previousCaptureMs, maxCaptureMs);
        telemetry.addData("Log storage", storageMode == null ? STORAGE_MODE : storageMode);
        if (writer != null) {
            telemetry.addData("Log buffered / dropped match / detail", "%d / %d / %d",
                    writer.getQueueSize(), writer.getDroppedMatch(), writer.getDroppedDetail());
            telemetry.addData("Log rows written", writer.getWritten());
            telemetry.addData("Log folder", writer.getDirectory().getName());
        }
    }

    /** Must be called before resetting subsystems. Closing drains asynchronously, even if flags are off. */
    public void stop() {
        if (!started) return;
        started = false;
        if (writer != null) {
            if (latest != null && ENABLE_MATCH_LOG) {
                latest.timeMs = (System.nanoTime() - startNanos) / 1e6;
                latest.epochMs = System.currentTimeMillis();
                if (latest.sequenceActive) recorder.event(latest, "SHOT_END", "OPMODE_STOP_ACTIVE_FEED");
                recorder.event(latest, "SESSION_END", "Last cached sample; " + RUN_NOTES);
            }
            writer.close();
        }
    }

    private String configuration() {
        TreeMap<String, String> values = new TreeMap<>();
        List<Class<?>> types = new ArrayList<>(Arrays.asList(RobotLogging2026.class,
                ShooterSubsystem2026.class, ShotSequenceController2026.class, IntakeWithSensorsSubsystem2026.class,
                TurretSubsystem2026.class, FlowerIntakeSubsystem2026.class, Pickles2026Teleop.class,
                ShotCalibrationTable2026.class, HiveVisionSubsystem2026.class));
        types.addAll(extraConfigurationTypes);
        try { types.add(Class.forName("org.firstinspires.ftc.teamcode.pedroPathing." + opmode)); }
        catch (ClassNotFoundException ignored) { /* Synthetic test session. */ }
        for (Class<?> type : types) for (Field f : type.getFields()) {
            if (!Modifier.isStatic(f.getModifiers()) || !(f.getType().isPrimitive()
                    || f.getType().isEnum() || f.getType() == String.class)) continue;
            try { values.put(type.getSimpleName() + "." + f.getName(), String.valueOf(f.get(null))); }
            catch (IllegalAccessException ignored) { /* Public fields only. */ }
        }
        values.put("alliance", String.valueOf(GlobalRobotData.allianceSide));
        ShotCalibrationTable2026.Sample[] samples = ShotCalibrationTable2026.SAMPLES;
        values.put("ShotCalibrationTable2026.SAMPLES.length", samples == null ? "null" : String.valueOf(samples.length));
        if (samples != null) for (int index = 0; index < samples.length; index++) {
            ShotCalibrationTable2026.Sample sample = samples[index];
            values.put("ShotCalibrationTable2026.SAMPLES[" + index + "]", sample == null ? "null"
                    : sample.robotX + "," + sample.robotY + "," + sample.flywheelRpm
                    + "," + sample.deltaAimX + "," + sample.deltaAimY);
        }
        // Public scalar reflection above deliberately skips arrays. Keep the actual shared
        // calibration rows too, so a mapped autonomous volley can be reproduced from its log.
        ShotTable.Shot[] mappedShots = ShotTable.SHOTS;
        values.put("ShotTable.SHOTS.length", mappedShots == null ? "null" : String.valueOf(mappedShots.length));
        if (mappedShots != null) for (int index = 0; index < mappedShots.length; index++) {
            ShotTable.Shot shot = mappedShots[index];
            values.put("ShotTable.SHOTS[" + index + "]", shot == null ? "null"
                    : shot.distanceInches + "," + shot.flywheelRpm + "," + shot.intakePower
                    + "," + shot.transferPower + "," + shot.feederPower);
        }
        String[] sideNames={"LOWER_RPM_POINTS","UPPER_RPM_POINTS"};
        ShotTable.RpmPoint[][] sideRows={ShotTable.LOWER_RPM_POINTS,ShotTable.UPPER_RPM_POINTS};
        for(int side=0;side<sideRows.length;side++) {
            ShotTable.RpmPoint[] points=sideRows[side];
            values.put("ShotTable."+sideNames[side]+".length",points==null?"null":String.valueOf(points.length));
            if(points!=null)for(int index=0;index<points.length;index++) {
                ShotTable.RpmPoint point=points[index];
                values.put("ShotTable."+sideNames[side]+"["+index+"]",point==null?"null":point.distanceInches+","+point.flywheelRpm);
            }
        }
        ShotTable.PositionRpmTrim[] rpmTrims=ShotTable.POSITION_RPM_TRIMS;
        values.put("ShotTable.POSITION_RPM_TRIMS.length",rpmTrims==null?"null":String.valueOf(rpmTrims.length));
        if(rpmTrims!=null)for(int index=0;index<rpmTrims.length;index++) {
            ShotTable.PositionRpmTrim trim=rpmTrims[index];
            values.put("ShotTable.POSITION_RPM_TRIMS["+index+"]",trim==null?"null":trim.robotX+","+trim.robotY+","+trim.deltaRpm+","+trim.radius+","+trim.confidence);
        }
        ShotTable.AimPoint[] aimPoints = ShotTable.AIM_POINTS;
        values.put("ShotTable.AIM_POINTS.length", aimPoints == null ? "null" : String.valueOf(aimPoints.length));
        if (aimPoints != null) for (int index = 0; index < aimPoints.length; index++) {
            ShotTable.AimPoint aim = aimPoints[index];
            values.put("ShotTable.AIM_POINTS[" + index + "]", aim == null ? "null" : aim.robotX + "," + aim.targetX);
        }
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.FieldAimTrim[] trims=
                org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.FIELD_AIM_TRIMS;
        values.put("PositionAimTable2026.FIELD_AIM_TRIMS.length",trims==null?"null":String.valueOf(trims.length));
        if(trims!=null)for(int index=0;index<trims.length;index++) {
            org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.FieldAimTrim trim=trims[index];
            values.put("PositionAimTable2026.FIELD_AIM_TRIMS["+index+"]",trim==null?"null":trim.robotX+","+trim.robotY+","+trim.deltaX+","+trim.radius+","+trim.confidence);
        }
        StringBuilder result = new StringBuilder();
        for (Map.Entry<String, String> entry : values.entrySet())
            result.append(entry.getKey()).append('=').append(entry.getValue()).append('\n');
        return result.toString();
    }

    private static double ageMs(long now, long sample) { return sample == 0 ? Double.NaN : (now - sample) / 1e6; }
    private static double finiteInterval(double value, double fallback) {
        return Double.isFinite(value) ? Math.max(0, value) : fallback;
    }
    private static String[] concatenate(String[] first, String[] second) {
        String[] result = Arrays.copyOf(first, first.length + second.length);
        System.arraycopy(second, 0, result, first.length, second.length);
        return result;
    }
}

package org.firstinspires.ftc.teamcode.logging;

/** Immutable-at-enqueue scalar snapshot; all angles/degrees and positions/inches are explicit. */
public final class RobotLogFrame2026 {
    public static final String[] HEADER = ("schema_version,session_id,opmode,phase,profile,"
            + "match_t_ms,epoch_ms,loop_index,loop_period_ms,previous_capture_ms,event,note,"
            + "stage,plan,robot_x_in,robot_y_in,robot_heading_deg,robot_vx_in_s,robot_vy_in_s,"
            + "robot_omega_deg_s,follower_busy,path_index,path_t,path_heading_goal_deg,"
            + "target_x_in,target_y_in,aim_requested,fire_requested,fire_permitted,rpm_source,"
            + "ball_count,beam_mask,occupied_mask,beam_sample_age_ms,feeding,sequence_id,"
            + "sequence_active,sequence_elapsed_s,sequence_start_t_ms,sequence_start_ball_count,"
            + "sequence_start_beam_mask,sequence_end_reason,shooter_enabled,target_rpm,measured_rpm,"
            + "battery_raw_v,battery_filtered_v,boost_requested,boost_applied,applied_power,"
            + "intake_mode,jam_reverse,flower_position,turret_mode,turret_state,"
            + "turret_measured_deg,turret_target_deg,turret_robot_relative_deg,"
            + "turret_velocity_deg_s,turret_aim_ready,turret_reachable,"
            + "dropped_match_rows,dropped_detail_rows,writer_queue_rows,"
            + "shooter_power_profile,shooter_startup_elapsed_s,shooter_startup_exit_reason,"
            + "intake_capacity_override,ball_count_recovery_events,test_suite,test_run_label,test_battery_condition,"
            + "test_trial_id,test_attempt_id,test_profile,test_condition,test_repetition,test_phase,"
            + "test_trial_elapsed_s,test_phase_elapsed_s,test_condition_elapsed_s,test_initial_target_rpm,"
            + "test_final_target_rpm,test_initial_measured_rpm,test_target_ramp_s,test_feed_delay_s,"
            + "test_confirmed_load,test_abort_reason,test_feed_enabled,"
            + "build_id,sequence_phase,sequence_gate_open_command_t_ms,sequence_feed_start_t_ms,"
            + "sequence_gate_delay_s,sequence_gate_wait_elapsed_s,middle_high_edge_armed,"
            + "middle_high_clear_s,upper_beams_overlap_s,ball_count_recovery_decision,ball_count_recovery_reason,"
            + "rpm_before_moving_compensation,moving_rpm_compensation,rpm_after_moving_compensation,"
            + "turret_left_command,turret_right_command,turret_raw_quad_ticks,turret_raw_analog_phase_deg,"
            + "turret_raw_analog_voltage,turret_feedback_trim_deg,turret_trim_limited,turret_encoder_disagreement_deg,"
            + "turret_feedback_error_deg,turret_learned_servo_zero_deg,"
            + "turret_integral_trim_deg,shot_rpm_ready,shooter_recovery_assist_power,"
            + "shot_rpm_gate_reason,shot_permission_reason,turret_integral_state,"
            + "turret_integral_reset_reason,turret_integral_reset_count,turret_calibration_summary,"
            + "turret_encoder_signed_disagreement_deg,shooter_power_request,shooter_slew_limited,shooter_active_slew_up_per_s,"
            + "shot_rpm_held,held_shot_rpm,shooter_feeding_load_support_power,"
            + "automatic_map_rpm,automatic_map_target_x_in,shot_tuning_mode,"
            + "selected_intake_power,selected_transfer_power,selected_feeder_power,"
            + "applied_intake_power,applied_transfer_power,applied_feeder_power,intake_control_mode,turret_angle_assist_deg,turret_settled_assist_deg,turret_common_error_deg,turret_settled_assist_state,gate_preopened_full,full_gate_backoff_active,full_gate_backoff_state,full_gate_backoff_elapsed_s,full_gate_backoff_command_rpm").split(",");

    public String session = "", opmode = "", phase = "", profile = "", stage = "", plan = "";
    public double timeMs, periodMs, previousCaptureMs;
    public long epochMs, loop;
    public double x = Double.NaN, y = Double.NaN, heading = Double.NaN;
    public double vx = Double.NaN, vy = Double.NaN, omega = Double.NaN;
    public boolean busy;
    public double pathIndex = Double.NaN, pathT = Double.NaN, pathHeading = Double.NaN;
    public double targetX = Double.NaN, targetY = Double.NaN;
    public boolean aimRequested, fireRequested;
    public Boolean firePermitted;
    public String rpmSource = "UNKNOWN";
    public int ballCount, beams, occupied, sequenceId, startBallCount, startBeams;
    public double beamAgeMs = Double.NaN, sequenceElapsed, sequenceStartMs;
    public boolean feeding, sequenceActive, shooterEnabled, boostRequested, boostApplied;
    public String endReason = "", intakeMode = "", flower = "UNKNOWN";
    public double targetRpm, measuredRpm, rawV, filteredV, appliedPower;
    public boolean jamReverse;
    public String turretMode = "UNAVAILABLE", turretState = "UNAVAILABLE";
    public double turretMeasured = Double.NaN, turretTarget = Double.NaN;
    public double turretRelative = Double.NaN, turretVelocity = Double.NaN;
    public boolean turretReady, turretReachable;
    public long droppedMatch, droppedDetail;
    public int queueRows;
    public String shooterPowerProfile = "OFF", shooterStartupExitReason = "";
    public double shooterStartupElapsed;
    public boolean intakeCapacityOverride;
    public int ballCountRecoveryEvents;
    public String testSuite="",testRunLabel="",testBatteryCondition="",testProfile="",testCondition="",testPhase="",testAbortReason="";
    public int testTrialId,testAttemptId,testRepetition,testConfirmedLoad;
    public boolean testFeedEnabled=true;
    public double testTrialElapsed=Double.NaN,testPhaseElapsed=Double.NaN,testConditionElapsed=Double.NaN;
    public double testInitialTarget=Double.NaN,testFinalTarget=Double.NaN,testInitialMeasured=Double.NaN;
    public double testRampSeconds=Double.NaN,testFeedDelaySeconds=Double.NaN;
    public String buildId = "", sequencePhase = "IDLE", recoveryDecision = "NO_SAMPLE", recoveryReason = "";
    public double gateOpenCommandMs = Double.NaN, feedStartMs = Double.NaN, gateDelaySeconds, gateWaitSeconds;
    public boolean middleHighEdgeArmed;
    public double middleHighClearSeconds, upperOverlapSeconds;
    public double rpmBeforeMovingCompensation = Double.NaN, movingRpmCompensation = Double.NaN;
    public double rpmAfterMovingCompensation = Double.NaN;
    public double turretLeftCommand = Double.NaN, turretRightCommand = Double.NaN;
    // NaN distinguishes an unavailable encoder from a real zero count.
    public double turretRawQuadTicks = Double.NaN, turretAnalogPhase = Double.NaN, turretAnalogVoltage = Double.NaN;
    public boolean gatePreopenedFull, fullGateBackoffActive;
    public String fullGateBackoffState="";
    public double fullGateBackoffElapsed, fullGateBackoffCommandRpm;
    public double turretSettledAssist = Double.NaN, turretCommonError = Double.NaN;
    public String turretSettledAssistState = "";
    public double turretAngleAssist = Double.NaN;
    public double turretFeedbackTrim = Double.NaN, turretEncoderDisagreement = Double.NaN;
    public Boolean turretTrimLimited;
    public double turretFeedbackError = Double.NaN, turretLearnedServoZero = Double.NaN;
    public double turretIntegralTrim = Double.NaN, shooterRecoveryAssistPower = Double.NaN;
    public Boolean shotRpmReady;
    public String shotRpmGateReason = "", shotPermissionReason = "", turretIntegralState = "";
    public String turretIntegralResetReason = "", turretCalibrationSummary = "";
    public int turretIntegralResetCount;
    public double turretSignedEncoderDisagreement = Double.NaN, shooterPowerRequest = Double.NaN;
    public double shooterActiveSlewUp = Double.NaN;
    public Boolean shooterSlewLimited;
    public boolean shotRpmHeld;
    public double heldShotRpm = Double.NaN, shooterFeedingLoadSupportPower = Double.NaN;

    public double automaticMapRpm = Double.NaN, automaticMapAimX = Double.NaN;
    public Boolean shotTuningMode;
    public double selectedIntakePower = Double.NaN, selectedTransferPower = Double.NaN, selectedFeederPower = Double.NaN;
    public double appliedIntakePower = Double.NaN, appliedTransferPower = Double.NaN, appliedFeederPower = Double.NaN;
    public String intakeControlMode = "";

    public Object[] values(String event, String note) {
        boolean experiment=!testSuite.isEmpty();
        return new Object[]{1, session, opmode, phase, profile, timeMs, epochMs, loop, periodMs,
                previousCaptureMs, event, note, stage, plan, x, y, heading, vx, vy, omega,
                busy, pathIndex, pathT, pathHeading, targetX, targetY, aimRequested,
                fireRequested, firePermitted, rpmSource, ballCount, beams, occupied, beamAgeMs,
                feeding, sequenceId, sequenceActive, sequenceElapsed, sequenceStartMs,
                startBallCount, startBeams, endReason, shooterEnabled, targetRpm, measuredRpm,
                rawV, filteredV, boostRequested, boostApplied, appliedPower, intakeMode,
                jamReverse, flower, turretMode, turretState, turretMeasured, turretTarget,
                turretRelative, turretVelocity, turretReady, turretReachable,
                droppedMatch, droppedDetail, queueRows, shooterPowerProfile,
                shooterStartupElapsed, shooterStartupExitReason, intakeCapacityOverride, ballCountRecoveryEvents,
                testSuite,testRunLabel,testBatteryCondition,experiment?testTrialId:null,experiment?testAttemptId:null,
                testProfile,testCondition,experiment?testRepetition:null,testPhase,
                experiment?testTrialElapsed:null,experiment?testPhaseElapsed:null,experiment?testConditionElapsed:null,
                experiment?testInitialTarget:null,experiment?testFinalTarget:null,experiment?testInitialMeasured:null,
                experiment?testRampSeconds:null,experiment?testFeedDelaySeconds:null,experiment?testConfirmedLoad:null,testAbortReason,
                experiment?testFeedEnabled:null,buildId,sequencePhase,gateOpenCommandMs,feedStartMs,
                gateDelaySeconds,gateWaitSeconds,middleHighEdgeArmed,middleHighClearSeconds,upperOverlapSeconds,
                recoveryDecision,recoveryReason,rpmBeforeMovingCompensation,movingRpmCompensation,rpmAfterMovingCompensation,
                turretLeftCommand,turretRightCommand,turretRawQuadTicks,turretAnalogPhase,turretAnalogVoltage,
                turretFeedbackTrim,turretTrimLimited,turretEncoderDisagreement,turretFeedbackError,turretLearnedServoZero,
                turretIntegralTrim,shotRpmReady,shooterRecoveryAssistPower,
                shotRpmGateReason,shotPermissionReason,turretIntegralState,turretIntegralResetReason,
                turretIntegralResetCount,turretCalibrationSummary,turretSignedEncoderDisagreement,
                shooterPowerRequest,shooterSlewLimited,shooterActiveSlewUp,
                shotRpmHeld,heldShotRpm,shooterFeedingLoadSupportPower,
                automaticMapRpm,automaticMapAimX,shotTuningMode,
                selectedIntakePower,selectedTransferPower,selectedFeederPower,
                appliedIntakePower,appliedTransferPower,appliedFeederPower,intakeControlMode,turretAngleAssist,turretSettledAssist,turretCommonError,turretSettledAssistState,gatePreopenedFull,fullGateBackoffActive,fullGateBackoffState,fullGateBackoffElapsed,fullGateBackoffCommandRpm};
    }
}

package org.firstinspires.ftc.teamcode.logging;

import java.util.Objects;

/** Hardware-free event detection. A beam edge is an observation, never a claimed score. */
public final class MatchLogRecorder2026 {
    private final AsyncCsvWriter2026.Sink sink;
    private RobotLogFrame2026 previous;
    private double lastSampleMs = Double.NEGATIVE_INFINITY;
    private boolean enabledPreviously;

    public MatchLogRecorder2026(AsyncCsvWriter2026.Sink sink) { this.sink = sink; }

    public void update(RobotLogFrame2026 frame, boolean enabled, double intervalMs) {
        if (enabled && !frame.turretCalibrationSummary.isEmpty()
                && (!enabledPreviously || previous == null
                || !frame.turretCalibrationSummary.equals(previous.turretCalibrationSummary)))
            event(frame, "TURRET_CALIBRATION", frame.turretCalibrationSummary);
        if (enabled && previous != null && frame.turretIntegralResetCount != previous.turretIntegralResetCount)
            event(frame, "TURRET_INTEGRAL_RESET", frame.turretIntegralResetReason);
        if (enabled && frame.fireRequested && (previous == null
                || !frame.shotPermissionReason.equals(previous.shotPermissionReason)
                || !frame.shotRpmGateReason.equals(previous.shotRpmGateReason)))
            event(frame, "SHOT_GATE_REASON", frame.shotPermissionReason + "; rpm=" + frame.shotRpmGateReason);
        if (enabled && !enabledPreviously) event(frame, "LOG_RESUME", "Basic stream enabled");
        if (enabled && previous == null && frame.sequenceId > 0)
            event(frame, "SHOT_START", "First observed shot request; feeding may wait for gate; not a verified launch");
        if(enabled && previous==null && !frame.testSuite.isEmpty()) {
            if(frame.testAttemptId>0)event(frame,"TEST_TRIAL_START",frame.testFeedEnabled?
                    "First observed test attempt; operator confirmed four loaded":"First observed unloaded test; operator confirmed empty");
            event(frame,"TEST_PHASE",frame.testPhase);
        }
        if (enabled && previous != null) {
            if(!frame.testSuite.isEmpty()) {
                if(frame.testAttemptId>0 && frame.testAttemptId!=previous.testAttemptId)
                    event(frame,"TEST_TRIAL_START",frame.testFeedEnabled?
                            "Operator confirmed four loaded; not a sensor-verified ball count":"Operator confirmed empty; no automatic feeding");
                if(!frame.testPhase.equals(previous.testPhase) || frame.testTrialId!=previous.testTrialId)
                    event(frame,"TEST_PHASE",frame.testPhase);
                if(frame.testPhase.equals("FEEDING") && !previous.testPhase.equals("FEEDING"))
                    event(frame,"TEST_FEED_CUE","White LED cue at commanded feed; not measured ball contact/exit");
            }
            if (frame.sequenceId != previous.sequenceId)
                event(frame, "SHOT_START", "Shot sequence requested; feeding may wait for gate; not a verified launch");
            if (previous.sequenceActive && (!frame.sequenceActive || frame.sequenceId != previous.sequenceId))
                event(frame, "SHOT_END", frame.endReason);
            int changed = frame.beams ^ previous.beams;
            if (changed != 0) event(frame, "BEAM_EDGE", "changed_mask=" + changed);
            if (frame.ballCount != previous.ballCount)
                event(frame, "BALL_COUNT", "Tracked occupancy; cleared when feeding begins");
            if (frame.ballCountRecoveryEvents != previous.ballCountRecoveryEvents)
                event(frame, "BALL_COUNT_RECOVERY", frame.recoveryReason + "; not a verified physical count");
            if (frame.intakeCapacityOverride != previous.intakeCapacityOverride)
                event(frame, "INTAKE_OVERRIDE", frame.intakeCapacityOverride ? "HELD" : "RELEASED_OR_STOPPED");
            if (!frame.stage.equals(previous.stage) || !frame.plan.equals(previous.plan))
                event(frame, "STAGE", frame.stage);
            if (frame.fireRequested != previous.fireRequested
                    || !Objects.equals(frame.firePermitted, previous.firePermitted))
                event(frame, "FIRE_REQUEST", "Request/interlock state; not a verified launch");
            if (!frame.turretState.equals(previous.turretState))
                event(frame, "TURRET_STATE", frame.turretState);
            if (!frame.shooterPowerProfile.equals(previous.shooterPowerProfile)
                    || !frame.shooterStartupExitReason.equals(previous.shooterStartupExitReason))
                event(frame, "SHOOTER_PROFILE", frame.shooterStartupExitReason);
            if (frame.feeding != previous.feeding || frame.boostRequested != previous.boostRequested
                    || frame.shooterEnabled != previous.shooterEnabled
                    || !frame.intakeMode.equals(previous.intakeMode) || frame.jamReverse != previous.jamReverse
                    || !frame.flower.equals(previous.flower)) event(frame, "OUTPUT_STATE", "");
        }
        if (enabled && frame.sequencePhase.equals("GATE_PREPARATION")
                && (previous == null || frame.sequenceId != previous.sequenceId
                || !frame.sequencePhase.equals(previous.sequencePhase)))
            event(frame, "SHOT_GATE_PREPARATION", "Motors stopped; gate opening before feed");
        if (enabled && Double.isFinite(frame.feedStartMs)
                && (previous == null || frame.sequenceId != previous.sequenceId
                || !Double.isFinite(previous.feedStartMs)))
            event(frame, "SHOT_FEED_START", "Feed requested after gate preparation; not a measured launch");
        if (enabled && frame.timeMs - lastSampleMs >= Math.max(0, intervalMs)) {
            event(frame, "SAMPLE", "");
            lastSampleMs = frame.timeMs;
        }
        enabledPreviously = enabled;
        previous = frame;
    }

    public void event(RobotLogFrame2026 frame, String event, String note) {
        sink.write(false, frame.values(event, note));
    }
}

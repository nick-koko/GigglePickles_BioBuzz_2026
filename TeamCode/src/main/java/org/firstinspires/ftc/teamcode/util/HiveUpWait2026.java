package org.firstinspires.ftc.teamcode.util;

/**
 * Reusable bounded hive wait; observes evidence and returns an outcome, never shoots or drives.
 * Owner: BioBuzz vision/autonomous. Guide: doc/file-guides/HiveUpWait2026.md.
 */
public final class HiveUpWait2026 {
    public enum Result { IDLE, WAITING, VISION_UP_SETTLED, TIMED_OUT, CANCELLED }
    public enum Observation { UNKNOWN, UP, DOWN }

    private Result result = Result.IDLE;
    private Observation lastObservation = Observation.UNKNOWN;
    private long referenceNanos, startedNanos, lastNow;
    private double timeoutSeconds, settleSeconds, continuousUpSeconds;
    private double graceDeadlineSeconds = Double.NaN;
    private boolean visionEnabled, sawConfirmedUp;
    private boolean snapshotCheck;
    private boolean snapshotUpGrace;
    private long graceUpSinceNanos;

    public static void validateSettings(double timeoutSeconds, double settleSeconds) {
        if (!Double.isFinite(timeoutSeconds) || timeoutSeconds < 0
                || !Double.isFinite(settleSeconds) || settleSeconds < 0) {
            throw new IllegalArgumentException("Hive wait timeout and UP settling delay must be finite and nonnegative");
        }
    }

    public void reset() {
        result = Result.IDLE;
        lastObservation = Observation.UNKNOWN;
        referenceNanos = startedNanos = lastNow = 0L;
        timeoutSeconds = settleSeconds = continuousUpSeconds = 0;
        graceDeadlineSeconds = Double.NaN;
        visionEnabled = sawConfirmedUp = false;
        snapshotCheck = false;
        snapshotUpGrace = false;
        graceUpSinceNanos = 0L;
    }

    /** The reference can precede command entry: Play, a completed feed, or another chosen event. */
    public void start(long now, long reference, double timeout, double settle, boolean useVision) {
        validateSettings(timeout, settle);
        if (reference > now) throw new IllegalArgumentException("Hive wait reference cannot be in the future");
        reset();
        result = Result.WAITING;
        referenceNanos = reference;
        startedNanos = lastNow = now;
        timeoutSeconds = timeout;
        settleSeconds = settle;
        visionEnabled = useVision;
    }

    /** Local positive-UP check with a hard timeout; fresh continuous approach evidence can qualify. */
    public void startSnapshotCheck(long now, double timeout, double settle) {
        startDeadlineCheck(now, now, timeout, settle);
    }

    /** Local check: finish the UP streak present at timeout, but never restart grace after a loss. */
    public void startSnapshotCheckWithUpGrace(long now, double timeout, double settle) {
        startDeadlineCheckWithUpGrace(now, now, timeout, settle, true);
    }

    /** Same bounded UP grace with an existing clock anchor; disabled vision remains timer-only. */
    public void startDeadlineCheckWithUpGrace(long now, long reference, double timeout, double settle,
                                             boolean useVision) {
        start(now, reference, timeout, settle, useVision);
        snapshotCheck = snapshotUpGrace = true;
    }

    /** Hard deadline measured from Play or another existing anchor, without late-UP grace. */
    public void startDeadlineCheck(long now, long reference, double timeout, double settle) {
        start(now, reference, timeout, settle, true);
        snapshotCheck = true;
    }

    /**
     * upSince is zero without currently fresh, continuously confirmed UP evidence for this face.
     * It may precede command entry, allowing settled evidence gathered during the approach.
     */
    public void update(long now, Observation observation, long upSince) {
        if (result != Result.WAITING) return;
        if (now < lastNow) throw new IllegalArgumentException("Hive wait requires a monotonic clock");
        lastNow = now;
        lastObservation = java.util.Objects.requireNonNull(observation, "Hive wait observation is required");
        boolean confirmedUp = observation == Observation.UP && upSince != 0L && upSince <= now;
        if (observation == Observation.UP && !confirmedUp) lastObservation = Observation.UNKNOWN;
        continuousUpSeconds = confirmedUp
                ? (now - (snapshotCheck ? upSince : Math.max(referenceNanos, upSince))) / 1e9 : 0;
        sawConfirmedUp |= confirmedUp;

        if (snapshotCheck) {
            if (snapshotUpGrace) {
                updateSnapshotWithUpGrace(confirmedUp, upSince);
                return;
            }
            // A late loop cannot extend the window for UP that settled only after its deadline.
            double settledAt = confirmedUp ? (upSince - referenceNanos) / 1e9 + settleSeconds
                    : Double.POSITIVE_INFINITY;
            if (confirmedUp && continuousUpSeconds >= settleSeconds && settledAt <= timeoutSeconds)
                result = Result.VISION_UP_SETTLED;
            else if (getReferenceElapsedSeconds() >= timeoutSeconds) result = Result.TIMED_OUT;
            return;
        }

        if (visionEnabled && confirmedUp) {
            if (continuousUpSeconds >= settleSeconds) {
                result = Result.VISION_UP_SETTLED;
                return;
            }
            if (getReferenceElapsedSeconds() >= timeoutSeconds) {
                // A just-seen tip gets the remainder of its short settle delay. Repeatedly
                // changing evidence cannot renew that grace and postpone timeout forever.
                if (!Double.isFinite(graceDeadlineSeconds))
                    graceDeadlineSeconds = getReferenceElapsedSeconds() + settleSeconds - continuousUpSeconds;
                if (getReferenceElapsedSeconds() >= graceDeadlineSeconds) result = Result.TIMED_OUT;
            }
            return;
        }
        if (getReferenceElapsedSeconds() >= timeoutSeconds) result = Result.TIMED_OUT;
    }

    private void updateSnapshotWithUpGrace(boolean confirmedUp, long upSince) {
        if (!visionEnabled) {
            if (getReferenceElapsedSeconds() >= timeoutSeconds) result = Result.TIMED_OUT;
            return;
        }
        double upStartedAt = confirmedUp ? (upSince - referenceNanos) / 1e9
                : Double.POSITIVE_INFINITY;
        double settledAt = upStartedAt + settleSeconds;
        if (Double.isFinite(graceDeadlineSeconds)) {
            // Timestamp identity catches a lost/reacquired streak even between command updates.
            if (!confirmedUp || upSince != graceUpSinceNanos) result = Result.TIMED_OUT;
            else if (continuousUpSeconds >= settleSeconds && settledAt <= graceDeadlineSeconds)
                result = Result.VISION_UP_SETTLED;
            else if (getReferenceElapsedSeconds() >= graceDeadlineSeconds) result = Result.TIMED_OUT;
            return;
        }
        if (confirmedUp && continuousUpSeconds >= settleSeconds && settledAt <= timeoutSeconds) {
            result = Result.VISION_UP_SETTLED;
        } else if (getReferenceElapsedSeconds() >= timeoutSeconds) {
            // Only already-confirmed UP may earn grace; first confirmation after timeout cannot.
            if (!confirmedUp || upStartedAt > timeoutSeconds) {
                result = Result.TIMED_OUT;
                return;
            }
            graceUpSinceNanos = upSince;
            graceDeadlineSeconds = Math.min(timeoutSeconds + settleSeconds, settledAt);
            if (continuousUpSeconds >= settleSeconds && settledAt <= graceDeadlineSeconds)
                result = Result.VISION_UP_SETTLED;
            else if (getReferenceElapsedSeconds() >= graceDeadlineSeconds) result = Result.TIMED_OUT;
        }
    }

    public void cancel(long now) {
        if (result != Result.WAITING) return;
        lastNow = Math.max(lastNow, now);
        result = Result.CANCELLED;
    }

    public Result getResult() { return result; }
    public Observation getLastObservation() { return lastObservation; }
    public boolean hasSeenConfirmedUp() { return sawConfirmedUp; }
    public boolean isWaiting() { return result == Result.WAITING; }
    public boolean isFinished() { return result == Result.VISION_UP_SETTLED || result == Result.TIMED_OUT || result == Result.CANCELLED; }
    public double getReferenceElapsedSeconds() { return (lastNow - referenceNanos) / 1e9; }
    public double getWaitElapsedSeconds() { return (lastNow - startedNanos) / 1e9; }
    public double getContinuousUpSeconds() { return continuousUpSeconds; }
    public String describe() {
        return "result=" + result + " observation=" + lastObservation + " vision_enabled=" + visionEnabled
                + " reference_elapsed_s=" + getReferenceElapsedSeconds() + " wait_elapsed_s=" + getWaitElapsedSeconds()
                + " timeout_s=" + timeoutSeconds + " settle_s=" + settleSeconds
                + " confirmed_up_s=" + continuousUpSeconds + " saw_confirmed_up=" + sawConfirmedUp
                + " hard_deadline=" + (snapshotCheck && !snapshotUpGrace)
                + " up_grace=" + snapshotUpGrace + " grace_deadline_s=" + graceDeadlineSeconds;
    }
}

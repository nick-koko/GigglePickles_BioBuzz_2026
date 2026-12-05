package org.firstinspires.ftc.teamcode.util;

/**
 * Bounded decision after a far volley: a confirmed tip selects CLOSE, otherwise help FAR.
 * Owner: BioBuzz vision/autonomous. Guide: doc/file-guides/CloseShootingAloneWithTurret.md.
 */
public final class HiveTipDecision2026 {
    // UNKNOWN is a fresh image with no matching tag; UNAVAILABLE is unusable camera evidence.
    public enum Observation { UNKNOWN, UP, DOWN, UNAVAILABLE }
    public enum Result { IDLE, WAITING, TIPPED_DOWN, STILL_UP_AT_TIMEOUT, UNKNOWN_AT_TIMEOUT, CANCELLED }

    private Result result = Result.IDLE;
    private Observation lastObservation = Observation.UNKNOWN;
    private long startedNanos, lastNow;
    private double timeoutSeconds;
    private double minimumUpSeconds, missingConfirmSeconds;
    private boolean upObserved;
    private long missingSinceNanos;

    public static void validateTimeout(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0) {
            throw new IllegalArgumentException("Last-shot hive tip timeout must be finite and nonnegative");
        }
    }

    public void reset() {
        result = Result.IDLE;
        lastObservation = Observation.UNKNOWN;
        startedNanos = lastNow = 0L;
        timeoutSeconds = 0;
        minimumUpSeconds = missingConfirmSeconds = 0;
        upObserved = false;
        missingSinceNanos = 0L;
    }

    public void start(long now, double timeout) {
        start(now, timeout, 1.0, 0.25);
    }

    public static void validateSettings(double timeout, double minimumUp, double missingConfirm) {
        validateTimeout(timeout);
        if (!Double.isFinite(minimumUp) || minimumUp < 0 || minimumUp > timeout
                || !Double.isFinite(missingConfirm) || missingConfirm < 0) {
            throw new IllegalArgumentException("Hive tip wait needs 0 <= minimum UP time <= timeout and a nonnegative missing-tag debounce");
        }
    }

    /** now is the second FAR feed's completion time, not the command's later start time. */
    public void start(long now, double timeout, double minimumUp, double missingConfirm) {
        validateSettings(timeout, minimumUp, missingConfirm);
        reset();
        startedNanos = lastNow = now;
        timeoutSeconds = timeout;
        minimumUpSeconds = minimumUp;
        missingConfirmSeconds = missingConfirm;
        result = Result.WAITING;
    }

    /** Require UP here, followed by sustained tag loss after the expected minimum UP time. */
    public void update(long now, Observation observation) {
        if (result != Result.WAITING) return;
        if (now < lastNow) throw new IllegalArgumentException("Hive tip decision requires a monotonic clock");
        lastNow = now;
        lastObservation = java.util.Objects.requireNonNull(observation, "Hive observation is required");
        if (observation == Observation.UP) {
            upObserved = true;
            missingSinceNanos = 0L;
        } else if (observation == Observation.UNAVAILABLE || getElapsedSeconds() < minimumUpSeconds) {
            // Early disappearance or camera faults cannot become a tip merely by waiting longer.
            upObserved = false;
            missingSinceNanos = 0L;
        } else if (upObserved) {
            if (missingSinceNanos == 0L) missingSinceNanos = now;
            if ((now - missingSinceNanos) / 1e9 >= missingConfirmSeconds) result = Result.TIPPED_DOWN;
        }
        if (result == Result.WAITING && getElapsedSeconds() >= timeoutSeconds) {
            result = observation == Observation.UP ? Result.STILL_UP_AT_TIMEOUT : Result.UNKNOWN_AT_TIMEOUT;
        }
    }

    public void cancel(long now) {
        if (result != Result.WAITING) return;
        lastNow = Math.max(lastNow, now);
        result = Result.CANCELLED;
    }

    public Result getResult() { return result; }
    public Observation getLastObservation() { return lastObservation; }
    public boolean isWaiting() { return result == Result.WAITING; }
    public boolean isFinished() {
        return result == Result.TIPPED_DOWN || result == Result.STILL_UP_AT_TIMEOUT
                || result == Result.UNKNOWN_AT_TIMEOUT;
    }
    public boolean shouldShootLastFromFar() {
        if (!isFinished()) throw new IllegalStateException("Hive tip decision has not finished");
        return result != Result.TIPPED_DOWN;
    }
    public double getElapsedSeconds() { return (lastNow - startedNanos) / 1e9; }
    public String describe() {
        return "result=" + result + " observation=" + lastObservation
                + " elapsed_s=" + getElapsedSeconds() + " timeout_s=" + timeoutSeconds
                + " minimum_up_s=" + minimumUpSeconds + " up_observed=" + upObserved
                + " missing_s=" + (missingSinceNanos == 0L ? 0 : (lastNow - missingSinceNanos) / 1e9);
    }
}

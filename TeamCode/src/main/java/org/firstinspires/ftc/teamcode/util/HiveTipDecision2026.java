package org.firstinspires.ftc.teamcode.util;

/**
 * Bounded decision after a far volley: a confirmed tip selects CLOSE, otherwise help FAR.
 * Owner: BioBuzz vision/autonomous. Guide: doc/file-guides/CloseShootingAloneWithTurret.md.
 */
public final class HiveTipDecision2026 {
    public enum Observation { UNKNOWN, UP, DOWN }
    public enum Result { IDLE, WAITING, TIPPED_DOWN, STILL_UP_AT_TIMEOUT, UNKNOWN_AT_TIMEOUT, CANCELLED }

    private Result result = Result.IDLE;
    private Observation lastObservation = Observation.UNKNOWN;
    private long startedNanos, lastNow;
    private double timeoutSeconds;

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
    }

    public void start(long now, double timeout) {
        validateTimeout(timeout);
        reset();
        startedNanos = lastNow = now;
        timeoutSeconds = timeout;
        result = Result.WAITING;
    }

    /** Only fresh, face-specific, debounced observations belong here; missing/stale data is UNKNOWN. */
    public void update(long now, Observation observation) {
        if (result != Result.WAITING) return;
        if (now < lastNow) throw new IllegalArgumentException("Hive tip decision requires a monotonic clock");
        lastNow = now;
        lastObservation = java.util.Objects.requireNonNull(observation, "Hive observation is required");
        if (observation == Observation.DOWN) {
            result = Result.TIPPED_DOWN;
        } else if (getElapsedSeconds() >= timeoutSeconds) {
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
                + " elapsed_s=" + getElapsedSeconds() + " timeout_s=" + timeoutSeconds;
    }
}

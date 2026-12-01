package org.firstinspires.ftc.teamcode.util;

/** Camera-frame debounce and freshness, independent of FTC hardware and wall-clock time. */
public final class HiveVisionTracker2026 {
    public enum State { UNKNOWN, UP, DOWN }
    private final int expectedPipeline;
    private int upConfirmFrames;
    private long maxFrameAgeNanos;
    private double downConfirmSeconds;
    private State state = State.UNKNOWN;
    private String reason = "WAITING_FOR_CAMERA";
    private double cameraTimestamp = Double.NaN;
    private long lastFrameAdvanceNanos, nowNanos, missStartNanos;
    private boolean missing, clearView, frameUsable;
    private int seenFrames;

    public HiveVisionTracker2026(int pipeline, int upFrames, long maxAgeMs, double downSeconds) {
        if (pipeline < 0 || pipeline > 9) throw new IllegalArgumentException("HiveVision PIPELINE_INDEX must be 0-9");
        expectedPipeline = pipeline;
        configure(upFrames, maxAgeMs, downSeconds);
    }

    public void configure(int upFrames, long maxAgeMs, double downSeconds) {
        if (upFrames < 1) throw new IllegalArgumentException("HiveVision UP_CONFIRM_FRAMES must be at least 1");
        if (maxAgeMs <= 0 || maxAgeMs > Long.MAX_VALUE / 1_000_000L) {
            throw new IllegalArgumentException("HiveVision MAX_RESULT_STALENESS_MS must be positive and representable");
        }
        if (!Double.isFinite(downSeconds) || downSeconds < 0) {
            throw new IllegalArgumentException("HiveVision DOWN_CONFIRM_SECONDS must be finite and nonnegative");
        }
        upConfirmFrames = upFrames;
        maxFrameAgeNanos = maxAgeMs * 1_000_000L;
        downConfirmSeconds = downSeconds;
    }

    /** Reset alliance evidence without letting the same old image become a new camera frame. */
    public void resetDetection() { clearEvidence(); frameUsable = false; reason = "WAITING_FOR_NEW_FRAME"; }

    /** Returns true only when this call accepted a distinct camera image. */
    public boolean update(long now, boolean transportFresh, int actualPipeline,
                          double timestamp, boolean allianceTagVisible, boolean clearHiveView) {
        nowNanos = now;
        frameUsable = false;
        if (clearView != clearHiveView) {
            clearView = clearHiveView;
            missing = false;
            if (state == State.DOWN) state = State.UNKNOWN;
        }
        if (!transportFresh) return invalidate("TRANSPORT_STALE");
        if (actualPipeline != expectedPipeline) return invalidate("WRONG_PIPELINE");
        if (!Double.isFinite(timestamp) || timestamp < 0) return invalidate("INVALID_CAMERA_TIMESTAMP");
        boolean newFrame = !Double.isFinite(cameraTimestamp) || timestamp != cameraTimestamp;
        boolean gap = Double.isFinite(cameraTimestamp) && now - lastFrameAdvanceNanos > maxFrameAgeNanos;
        if (gap) clearEvidence();
        if (!newFrame) {
            if (gap) return invalidate("CAMERA_FRAME_FROZEN");
            frameUsable = true;
            // Repeated HTTP receipts cannot confirm UP, advance DOWN, or recover lost evidence.
            if (state == State.UNKNOWN && seenFrames == 0) reason = "WAITING_FOR_NEW_FRAME";
            return false;
        }
        if (Double.isFinite(cameraTimestamp) && timestamp < cameraTimestamp) clearEvidence(); // Camera reboot.
        frameUsable = true;
        cameraTimestamp = timestamp;
        lastFrameAdvanceNanos = now;
        if (allianceTagVisible) {
            missing = false;
            seenFrames = Math.min(upConfirmFrames, seenFrames + 1);
            if (seenFrames >= upConfirmFrames) {
                state = State.UP;
                reason = "ALLIANCE_TAG_CONFIRMED";
            } else reason = "ALLIANCE_TAG_CONFIRMING";
        } else {
            seenFrames = 0;
            if (!missing) { missing = true; missStartNanos = now; }
            if ((now - missStartNanos) / 1e9 >= downConfirmSeconds) {
                state = clearView ? State.DOWN : State.UNKNOWN;
                reason = clearView ? "NO_TAG_WITH_CLEAR_HIVE_VIEW" : "NO_TAG_VIEW_UNCONFIRMED";
            } else reason = "ALLIANCE_TAG_MISS_PENDING";
        }
        return true;
    }

    private boolean invalidate(String why) { clearEvidence(); reason = why; return false; }
    private void clearEvidence() { state = State.UNKNOWN; seenFrames = 0; missing = false; }
    public State getState() { return state; }
    public String getReason() { return reason; }
    public boolean isFrameUsable() { return frameUsable; }
    public boolean isTagConfirmed() { return frameUsable && state == State.UP && seenFrames >= upConfirmFrames; }
    public int getExpectedPipeline() { return expectedPipeline; }
    public double getCameraTimestamp() { return cameraTimestamp; }
    public double getFrameAgeMs() {
        return Double.isFinite(cameraTimestamp) ? (nowNanos - lastFrameAdvanceNanos) / 1e6 : Double.NaN;
    }
}

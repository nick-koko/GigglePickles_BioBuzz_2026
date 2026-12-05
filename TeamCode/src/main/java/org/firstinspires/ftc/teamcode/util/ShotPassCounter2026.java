package org.firstinspires.ftc.teamcode.util;

/** Counts qualified blocked-to-clear cycles at one beam; these are not verified ball launches. */
public final class ShotPassCounter2026 {
    private int limit, passes;
    private double minBlockedSeconds, minClearSeconds;
    private long lastSample = Long.MIN_VALUE, blockedSince = Long.MIN_VALUE, clearSince = Long.MIN_VALUE;
    private boolean qualifiedBlock;

    public void reset(int limit, double minBlockedSeconds, double minClearSeconds) {
        if (limit < 0 || !Double.isFinite(minBlockedSeconds) || minBlockedSeconds < 0
                || !Double.isFinite(minClearSeconds) || minClearSeconds < 0)
            throw new IllegalArgumentException("Shot pass limit and beam confirmation times must be nonnegative and finite");
        this.limit = limit;
        this.minBlockedSeconds = minBlockedSeconds;
        this.minClearSeconds = minClearSeconds;
        passes = 0;
        lastSample = Long.MIN_VALUE;
        clearQualification();
    }

    /** Feed-phase samples only. Repeated cached samples cannot advance the count. */
    public void sample(boolean blocked, long sampleNanos) {
        if (limit == 0 || isLimitReached()) return;
        if (sampleNanos <= lastSample) {
            if (sampleNanos < lastSample) {
                lastSample = sampleNanos;
                clearQualification();
            }
            return;
        }
        lastSample = sampleNanos;
        if (blocked) {
            clearSince = Long.MIN_VALUE;
            if (blockedSince == Long.MIN_VALUE) blockedSince = sampleNanos;
            if ((sampleNanos - blockedSince) / 1e9 >= minBlockedSeconds) qualifiedBlock = true;
        } else {
            blockedSince = Long.MIN_VALUE;
            if (!qualifiedBlock) return;
            if (clearSince == Long.MIN_VALUE) clearSince = sampleNanos;
            if ((sampleNanos - clearSince) / 1e9 >= minClearSeconds) {
                passes++;
                clearQualification();
            }
        }
    }

    private void clearQualification() {
        blockedSince = clearSince = Long.MIN_VALUE;
        qualifiedBlock = false;
    }

    public int getPasses() { return passes; }
    public boolean isLimitReached() { return limit > 0 && passes >= limit; }
}

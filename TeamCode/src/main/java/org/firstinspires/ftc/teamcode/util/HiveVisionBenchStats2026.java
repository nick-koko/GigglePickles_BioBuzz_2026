package org.firstinspires.ftc.teamcode.util;

/** Statistics over distinct usable camera images, for comparing lighting and filters. */
public final class HiveVisionBenchStats2026 {
    private long startedNanos, lastFrameNumber, frames, tagFrames, gapStartedNanos;
    private boolean inGap;
    private double longestGapSeconds;

    public void reset(long now, long currentFrameNumber) {
        startedNanos = now;
        lastFrameNumber = currentFrameNumber;
        frames = tagFrames = 0;
        inGap = false;
        longestGapSeconds = 0;
    }
    public boolean recordFrame(long now, long frameNumber, boolean ourTagsVisible) {
        if (frameNumber <= lastFrameNumber) return false;
        lastFrameNumber = frameNumber;
        frames++;
        if (ourTagsVisible) {
            tagFrames++;
            if (inGap) longestGapSeconds = Math.max(longestGapSeconds, (now-gapStartedNanos)/1e9);
            inGap = false;
        } else if (!inGap) {
            inGap = true;
            gapStartedNanos = now;
        }
        return true;
    }
    public double getElapsedSeconds(long now) { return Math.max(0, now-startedNanos)/1e9; }
    public long getFrames() { return frames; }
    public long getTagFrames() { return tagFrames; }
    public double getDetectionPercent() { return frames == 0 ? Double.NaN : 100.0*tagFrames/frames; }
    public double getImagesPerSecond(long now) {
        double elapsed = getElapsedSeconds(now);
        return elapsed > 0 ? frames/elapsed : Double.NaN;
    }
    public double getCurrentGapSeconds(long now) { return inGap ? Math.max(0, now-gapStartedNanos)/1e9 : 0; }
    public double getLongestGapSeconds(long now) { return Math.max(longestGapSeconds, getCurrentGapSeconds(now)); }
}

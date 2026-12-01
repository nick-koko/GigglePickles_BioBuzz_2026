package org.firstinspires.ftc.teamcode.util;

/** Paired last-known hive states from positive UP observations. Loss of vision preserves history. */
public final class HiveFaceHistory2026 {
    public enum Face {
        UNKNOWN, NEAR, FAR;
        public Face opposite() { return this == NEAR ? FAR : this == FAR ? NEAR : UNKNOWN; }
    }
    public enum Evidence { NONE, TAG_OBSERVED_UP, OPPOSITE_FACE_INFERRED_DOWN }

    private Face lastUpFace = Face.UNKNOWN;
    private long observedNanos;
    private int observedTag = -1, changeCount;

    public boolean observeConfirmedFrame(HiveVisionTracker2026 tracker, boolean newFrame,
                                         Face face, int tagId, long nowNanos) {
        if (!newFrame || !tracker.isTagConfirmed() || face == null || face == Face.UNKNOWN || tagId < 0) return false;
        observeUp(face, tagId, nowNanos);
        return true;
    }

    /** Record an actually confirmed tag observation, never a no-tag DOWN inference. */
    public void observeUp(Face face, int tagId, long nowNanos) {
        if (face == null || face == Face.UNKNOWN) {
            throw new IllegalArgumentException("A confirmed UP observation must identify NEAR or FAR");
        }
        if (lastUpFace != face) changeCount++;
        lastUpFace = face;
        observedTag = tagId;
        observedNanos = nowNanos;
    }

    public HiveVisionTracker2026.State getLastKnownState(Face face) {
        if (face == null || face == Face.UNKNOWN || lastUpFace == Face.UNKNOWN) return HiveVisionTracker2026.State.UNKNOWN;
        return face == lastUpFace ? HiveVisionTracker2026.State.UP : HiveVisionTracker2026.State.DOWN;
    }
    public Evidence getEvidence(Face face) {
        if (getLastKnownState(face) == HiveVisionTracker2026.State.UNKNOWN) return Evidence.NONE;
        return face == lastUpFace ? Evidence.TAG_OBSERVED_UP : Evidence.OPPOSITE_FACE_INFERRED_DOWN;
    }
    public double getAgeSeconds(long nowNanos) {
        return lastUpFace == Face.UNKNOWN ? Double.NaN : Math.max(0, nowNanos - observedNanos) / 1e9;
    }
    public Face getLastObservedUpFace() { return lastUpFace; }
    public long getObservedNanos() { return observedNanos; }
    public int getObservedTagId() { return observedTag; }
    public int getChangeCount() { return changeCount; }

    /** A robot exactly on the divider has no unambiguous shooting face. */
    public static Face faceForRobotY(double y, double splitY) {
        if (!Double.isFinite(splitY)) throw new IllegalArgumentException("Hive face Y split must be finite");
        if (!Double.isFinite(y) || y == splitY) return Face.UNKNOWN;
        return y < splitY ? Face.NEAR : Face.FAR;
    }
}

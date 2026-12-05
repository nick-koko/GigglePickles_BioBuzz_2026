package org.firstinspires.ftc.teamcode;

import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.util.TurretController2026;
import org.firstinspires.ftc.teamcode.util.ShotSpotPoseHandoff2026;

public class GlobalRobotData {
    public static ShotSpotPoseHandoff2026 shotSpotPoseHandoff = null;
    public static boolean hasAutonRun = false;
    public static int endAutonBallCount = -1;
    public static Pose endAutonPose = null;
    public static double endAutonTurretAngleDegrees = Double.NaN;
    public static double endAutonTurretServoCommandAngleDegrees = Double.NaN;
    public static double endAutonTurretServoOffsetDegrees = Double.NaN;
    public static TurretController2026.Snapshot endAutonTurret2026 = null;

    private static AutonomousReference pendingAutonomousReference;
    private static long autonomousReferenceSequence;
    private static final String autonomousStoreId = java.util.UUID.randomUUID().toString();

    /** A complete, immutable publication; every pose accessor returns a copy. */
    public static final class AutonomousReference {
        public final long id;
        public final int ballCount;
        public final TurretController2026.Snapshot turret;
        private final Pose pose;

        private AutonomousReference(Pose pose, int balls, TurretController2026.Snapshot turret) {
            id = ++autonomousReferenceSequence;
            this.pose = pose.copy();
            ballCount = balls;
            this.turret = turret;
        }
        public Pose pose() { return pose.copy(); }
        public String describe() {
            return "reference=" + id + " pose=" + pose + " balls=" + ballCount
                    + " turret_reference=" + (turret != null);
        }
    }

    /** A new autonomous Init explicitly invalidates the previous run. */
    public static synchronized void clearAutonomousReference() {
        pendingAutonomousReference = null;
        hasAutonRun = false;
        endAutonPose = null;
        endAutonBallCount = -1;
        endAutonTurret2026 = null;
        endAutonTurretAngleDegrees = Double.NaN;
        endAutonTurretServoCommandAngleDegrees = Double.NaN;
        endAutonTurretServoOffsetDegrees = Double.NaN;
    }

    public static synchronized void publishAutonomousReference(Pose pose, int balls,
                                                               TurretController2026.Snapshot turret) {
        if (pose == null) { clearAutonomousReference(); return; }
        validateAutonomousPose(pose);
        pendingAutonomousReference = new AutonomousReference(pose, balls, turret);
        endAutonPose = pose.copy();
        endAutonBallCount = balls;
        endAutonTurret2026 = turret;
        endAutonTurretAngleDegrees = Double.NaN;
        endAutonTurretServoCommandAngleDegrees = Double.NaN;
        endAutonTurretServoOffsetDegrees = Double.NaN;
        hasAutonRun = true;
    }

    /** Repeated or cancelled Init must not consume the reference. */
    public static synchronized AutonomousReference peekAutonomousReference() {
        if (pendingAutonomousReference != null) return pendingAutonomousReference;
        if (!hasAutonRun) return null;
        validateAutonomousPose(endAutonPose);
        // Compatibility for older autonomous producers writing the public fields.
        pendingAutonomousReference = new AutonomousReference(endAutonPose, endAutonBallCount, endAutonTurret2026);
        return pendingAutonomousReference;
    }

    /** Only Play consumes the reference actually applied; never clear a newer publication. */
    public static synchronized boolean consumeAutonomousReference(AutonomousReference applied) {
        if (applied == null || applied != pendingAutonomousReference) return false;
        clearAutonomousReference();
        return true;
    }

    public static synchronized String describeAutonomousReference() {
        return "store_id=" + autonomousStoreId
                + " pending=" + (pendingAutonomousReference == null ? "NONE" : pendingAutonomousReference.describe())
                + " legacy_flag=" + hasAutonRun + " legacy_pose=" + endAutonPose;
    }

    private static void validateAutonomousPose(Pose pose) {
        if (pose == null || !Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
                || !Double.isFinite(pose.getHeading())
                || (pose.getX() == 0 && pose.getY() == 0 && pose.getHeading() == 0))
            throw new IllegalArgumentException("Autonomous handoff has an invalid pose; reinitialize autonomous");
    }

    public static COLOR allianceSide = COLOR.BLUE;
    public enum COLOR {
        RED,
        BLUE
    }
}



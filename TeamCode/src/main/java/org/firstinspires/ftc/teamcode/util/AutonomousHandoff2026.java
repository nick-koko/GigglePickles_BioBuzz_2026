package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.GlobalRobotData;

/** Keeps the active-loop reference separate from hardware readings taken during shutdown. */
public final class AutonomousHandoff2026 {
    private Pose pose;
    private int ballCount = -1;
    private TurretController2026.Snapshot turret;
    private int rejectedSamples;

    public void reset() {
        pose = null;
        ballCount = -1;
        turret = null;
        rejectedSamples = 0;
    }

    /** These field autos never start at the origin; (0,0,0) is their shutdown sentinel. */
    public static boolean validPose(Pose sample) {
        return sample != null && Double.isFinite(sample.getX()) && Double.isFinite(sample.getY())
                && Double.isFinite(sample.getHeading())
                && !(sample.getX() == 0.0 && sample.getY() == 0.0 && sample.getHeading() == 0.0);
    }

    /** Called while running, with the pose and already sampled turret reference from that loop. */
    public boolean capture(Pose sample, int count, TurretController2026.Snapshot reference) {
        if (!validPose(sample)) {
            rejectedSamples++;
            return false;
        }
        pose = sample.copy();
        ballCount = count;
        // A current fault/fallback deliberately supplies null, invalidating an older turret reference.
        turret = reference;
        return true;
    }

    /** No device reads: Stop may run after the SDK has disengaged the devices. */
    public boolean publish() {
        GlobalRobotData.endAutonPose = pose == null ? null : pose.copy();
        GlobalRobotData.endAutonBallCount = pose == null ? -1 : ballCount;
        GlobalRobotData.endAutonTurret2026 = pose == null ? null : turret;
        GlobalRobotData.endAutonTurretAngleDegrees = Double.NaN;
        GlobalRobotData.endAutonTurretServoCommandAngleDegrees = Double.NaN;
        GlobalRobotData.endAutonTurretServoOffsetDegrees = Double.NaN;
        GlobalRobotData.hasAutonRun = pose != null;
        return GlobalRobotData.hasAutonRun;
    }

    public Pose getPose() { return pose == null ? null : pose.copy(); }
    public TurretController2026.Snapshot getTurret() { return turret; }
    public int getRejectedSamples() { return rejectedSamples; }
    public String describe() {
        return "pose=" + pose + "; balls=" + ballCount + "; turret_reference=" + (turret != null)
                + "; rejected_pose_samples=" + rejectedSamples;
    }
}

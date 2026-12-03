package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.geometry.Pose;

/** One practice transition's measured field reference; never persisted across app restarts. */
public final class ShotSpotPoseHandoff2026 {
    public enum Source { MOVE_AUTO, SHOT_TEST }
    public enum Result { ARRIVED, SAVED_TEST_POSE, TIMED_OUT, STOPPED_EARLY }
    public final String spot;
    public final Source source;
    public final Result result;
    public final TurretController2026.Snapshot turretReference;
    private final Pose target,measured;
    public ShotSpotPoseHandoff2026(String spot,Pose target,Pose measured,Source source,Result result,
                                  TurretController2026.Snapshot turretReference) {
        if(spot==null||spot.isEmpty()||!finite(target)||source==null||result==null
                ||(measured!=null&&!finite(measured))||((result==Result.ARRIVED||result==Result.SAVED_TEST_POSE)&&measured==null))
            throw new IllegalArgumentException("Invalid shot-spot pose handoff");
        this.spot=spot;this.target=target.copy();this.measured=measured==null?null:measured.copy();
        this.source=source;this.result=result;this.turretReference=turretReference;
    }
    public Pose target() {return target.copy();}
    public Pose measured() {return measured==null?null:measured.copy();}
    public boolean usable() {return result==Result.ARRIVED||result==Result.SAVED_TEST_POSE;}
    public boolean matches(String selected,Pose declared) {
        return spot.equals(selected)&&finite(declared)&&Math.hypot(target.getX()-declared.getX(),target.getY()-declared.getY())<1e-6
                &&Math.abs(Math.atan2(Math.sin(target.getHeading()-declared.getHeading()),Math.cos(target.getHeading()-declared.getHeading())))<1e-6;
    }
    public static boolean finite(Pose p) {return p!=null&&Double.isFinite(p.getX())&&Double.isFinite(p.getY())&&Double.isFinite(p.getHeading());}
}

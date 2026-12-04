package org.firstinspires.ftc.teamcode.testing.shots;

import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.util.ShotSpotPoseHandoff2026;

/** Bounded arrival check independent of Pedro's path-end percentage. */
public final class ShotSpotArrival2026 {
    public enum State { WAITING, MOVING, ARRIVED, TIMED_OUT }
    private final Pose target;
    private final double positionTolerance,angleTolerance,maxSpeed,maxYaw,dwell,timeout;
    private long started,stableSince;
    private State state=State.WAITING;
    public ShotSpotArrival2026(Pose target,double positionTolerance,double angleDegrees,double maxSpeed,
                              double maxYawDegrees,double dwell,double timeout) {
        double[] settings={positionTolerance,angleDegrees,maxSpeed,maxYawDegrees,dwell,timeout};
        for(double value:settings)if(!Double.isFinite(value)||value<=0)throw new IllegalArgumentException("Arrival settings must be finite and positive");
        if(!ShotSpotPoseHandoff2026.finite(target)||timeout<dwell)throw new IllegalArgumentException("Invalid arrival target or timeout");
        this.target=target.copy();this.positionTolerance=positionTolerance;angleTolerance=Math.toRadians(angleDegrees);
        this.maxSpeed=maxSpeed;maxYaw=Math.toRadians(maxYawDegrees);this.dwell=dwell;this.timeout=timeout;
    }
    public void start(long now) {started=now;stableSince=0;state=State.MOVING;}
    public void update(long now,Pose pose,double speed,double yawRate,boolean localizationReady) {
        if(state!=State.MOVING)return;
        if(localizationReady&&atTarget(pose,speed,yawRate)) {
            if(stableSince==0)stableSince=now;
            if((now-stableSince)/1e9>=dwell)state=State.ARRIVED;
        } else stableSince=0;
        if(state==State.MOVING&&(now-started)/1e9>=timeout)state=State.TIMED_OUT;
    }
    public boolean atTarget(Pose pose,double speed,double yawRate) {
        return ShotSpotPoseHandoff2026.finite(pose)&&Double.isFinite(speed)&&Double.isFinite(yawRate)
                &&positionError(pose)<=positionTolerance&&headingError(pose)<=angleTolerance
                &&Math.abs(speed)<=maxSpeed&&Math.abs(yawRate)<=maxYaw;
    }
    public double positionError(Pose pose) {return Math.hypot(pose.getX()-target.getX(),pose.getY()-target.getY());}
    public double headingError(Pose pose) {double delta=pose.getHeading()-target.getHeading();return Math.abs(Math.atan2(Math.sin(delta),Math.cos(delta)));}
    public double elapsed(long now) {return state==State.WAITING?0:(now-started)/1e9;}
    public State state() {return state;}
}

package org.firstinspires.ftc.teamcode.testing.shots;

import org.firstinspires.ftc.teamcode.subsystems.AutonomousShooterStartup2026;
import static org.firstinspires.ftc.teamcode.testing.shots.AutonShotSpot2026.*;

/** One requested volley at a time; uses the same opening readiness gate as auto. */
public final class AutonShotSpotSession2026 {
    public enum Phase { LOADING, WAITING_FOR_STOP, READYING, FEEDING, PAUSED }
    public interface Ports {
        void spin(double rpm);void stopWheel();void stopCollection();void startFeed();void cancelFeed();
        boolean feedActive();String endReason();boolean wheelEnabled();double measuredRpm();long sampleNanos();
        boolean canShoot();boolean aligned();void event(String event,String note);
    }
    private final Ports ports;
    private final AutonomousShooterStartup2026 ready=new AutonomousShooterStartup2026();
    private final double aimWaitSeconds,stoppedRpm,minimumSpinupSeconds;
    private Profile profile,active;
    private Phase phase=Phase.PAUSED;
    private long aimWaitStarted,trialStarted;
    private int trial,repetition;
    private String readiness="",result="";
    private double initialRpm=Double.NaN;
    private boolean previousTrigger;
    public AutonShotSpotSession2026(Ports ports,double aimWaitSeconds,double stoppedRpm,double minimumSpinupSeconds) {
        if(!Double.isFinite(aimWaitSeconds)||aimWaitSeconds<0||!Double.isFinite(stoppedRpm)||stoppedRpm<=0)
            throw new IllegalArgumentException("Invalid shot-test aim wait or stopped RPM threshold");
        AutonomousShooterStartup2026.validateConfiguration(minimumSpinupSeconds);
        this.ports=ports;this.aimWaitSeconds=aimWaitSeconds;this.stoppedRpm=stoppedRpm;this.minimumSpinupSeconds=minimumSpinupSeconds;
    }
    public void start(Profile p) {setProfile(p);phase=Phase.LOADING;applyIdleWheel();}
    public void latchTrigger(boolean held) {previousTrigger=held;}
    public boolean trigger(long now,boolean held,boolean blocked) {
        boolean rising=held&&!previousTrigger;previousTrigger=held;
        return rising&&!blocked&&request(now);
    }
    public boolean setProfile(Profile p) {
        if(isBusy())return false;p.validate();profile=p.copy();repetition=0;
        if(phase==Phase.LOADING)applyIdleWheel();return true;
    }
    private void applyIdleWheel() {
        if(profile.wheelMode==WheelMode.ALREADY_RUNNING)ports.spin(profile.rpm);else ports.stopWheel();
    }
    public boolean request(long now) {
        if(isBusy())return false;
        active=profile.copy();ports.stopCollection();initialRpm=ports.measuredRpm();
        trial++;repetition++;trialStarted=now;aimWaitStarted=0;readiness="";result="";
        ports.event("SPOT_TRIAL_START","trial="+trial+" mode="+active.wheelMode+" rpm="+active.rpm+" initial_rpm="+initialRpm);
        if(active.wheelMode==WheelMode.OPENING_FROM_STOP) {ports.stopWheel();phase=Phase.WAITING_FOR_STOP;}
        else beginReady(now);
        return true;
    }
    private void beginReady(long now) {
        initialRpm=ports.measuredRpm();
        ports.spin(active.rpm);ready.reset();ready.start(now,minimumSpinupSeconds);phase=Phase.READYING;
    }
    public void tick(long now) {
        if(phase==Phase.WAITING_FOR_STOP) {
            long sample=ports.sampleNanos();
            if(sample>0&&sample<=now&&(now-sample)/1e9<=AutonomousShooterStartup2026.MAX_SAMPLE_AGE_SECONDS
                    &&Double.isFinite(ports.measuredRpm())&&Math.abs(ports.measuredRpm())<stoppedRpm)beginReady(now);
        }
        if(phase==Phase.READYING) {
            ready.update(now,ports.sampleNanos(),ports.measuredRpm(),active.rpm,ports.wheelEnabled());
            if(ready.isFinished()) {
                if(aimWaitStarted==0) {aimWaitStarted=now;ready.complete();readiness=ready.getResult();
                    ports.event("SHOOTER_STARTUP_GATE",readiness+" trial="+trial);}
                if(ports.canShoot()&&(ports.aligned()||(now-aimWaitStarted)/1e9>=aimWaitSeconds)) {
                    ports.event("AUTON_TURRET_AIM",ports.aligned()?"ALIGNED":"TIMEOUT_FEED_ANYWAY");
                    ports.startFeed();phase=Phase.FEEDING;
                }
            }
        }
        if(phase==Phase.FEEDING&&!ports.feedActive()) {
            result=ports.endReason();ports.stopCollection();
            ports.event("SPOT_TRIAL_COMPLETE","trial="+trial+" result="+result);
            phase=Phase.LOADING;active=null;applyIdleWheel();
        }
    }
    public void stop() {
        if(isBusy()) {result="OPERATOR_STOP";ports.event("SPOT_TRIAL_ABORTED","trial="+trial);}
        ports.cancelFeed();ports.stopWheel();ports.stopCollection();active=null;phase=Phase.PAUSED;
    }
    public void resume() {if(!isBusy()) {phase=Phase.LOADING;applyIdleWheel();}}
    public boolean isBusy() {return phase==Phase.WAITING_FOR_STOP||phase==Phase.READYING||phase==Phase.FEEDING;}
    public Profile aimProfile() {return active==null?profile:active;}
    public Phase getPhase() {return phase;}
    public int trial() {return trial;}
    public int repetition() {return repetition;}
    public double initialRpm() {return initialRpm;}
    public double elapsed(long now) {return trialStarted==0?0:(now-trialStarted)/1e9;}
    public String readiness() {return readiness;}
    public String result() {return result;}
}

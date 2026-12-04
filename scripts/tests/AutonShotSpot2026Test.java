import java.io.File;
import java.nio.file.Files;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import com.pedropathing.geometry.Pose;
import dev.nextftc.extensions.pedro.PedroComponent;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.testing.shots.*;
import org.firstinspires.ftc.teamcode.subsystems.AutonomousShooterStartup2026;
import static org.firstinspires.ftc.teamcode.testing.shots.AutonShotSpot2026.*;

/** Deterministic practice state machine, field references, and explicit-save recovery. */
public final class AutonShotSpot2026Test {
    private static int checks;
    public static void main(String[] args) throws Exception {
        posesMatchCompetition();aimFrames();persistentProfiles();openingAndRunning();faultAndStop();triggerEdges();
        System.out.println("Passed "+checks+" stationary autonomous shot-spot checks.");
    }
    private static Book defaults() {return AutonShotSpot2026.defaults(3100,3150,3150);}
    private static void posesMatchCompetition() {
        Book b=defaults();var auto=new CloseShootingAloneWithTurret();
        same("opening",Spot.OPENING.pose(b),auto.gardenintakeFromClose().getPoint(0),auto.gardenintakeFromClose().getHeadingGoal(0));
        same("far shot",Spot.FAR_SHOT.pose(b),auto.gardenToFarShooting().getPoint(1),auto.gardenToFarShooting().getHeadingGoal(1));
        same("far flower",Spot.FAR_FLOWER.pose(b),auto.flowerFar().getPoint(1),auto.flowerFar().getHeadingGoal(1));
        same("close shot",Spot.CLOSE_SHOT.pose(b),auto.closeShootingFromFlower().getPoint(1),auto.closeShootingFromFlower().getHeadingGoal(1));
        check("four presets plus custom",Spot.values().length==5);
        check("test has no drivetrain follower",new AutonShotSpotTest2026().getComponents().stream().noneMatch(c->c instanceof PedroComponent));
        b.customX=33;b.customY=110;b.customHeading=123;
        near("custom pose",Spot.CUSTOM.pose(b).getX(),33);
    }
    private static void aimFrames() {
        Profile p=defaults().profiles.get(Spot.FAR_SHOT.name());p.aimTrimDegrees=.5;
        Pose at=new Pose(35,120,Math.toRadians(125));
        double nominal=Math.toDegrees(Math.atan2(84-120,58.5-35));
        double[] aim=AutonShotSpot2026.aim(p,at,58.5,84);
        near("per-shot angular trim",aim[2],wrap(nominal+.5));
        double[] rotated=AutonShotSpot2026.aim(p,new Pose(35,120,Math.toRadians(128)),58.5,84);
        near("field aim unaffected by chassis yaw",rotated[2],aim[2]);
        near("virtual target keeps goal distance",Math.hypot(aim[0]-35,aim[1]-120),Math.hypot(58.5-35,84-120));
        double shifted=AutonShotSpot2026.aim(p,new Pose(37,120,Math.toRadians(125)),58.5,84)[2];
        check("goal mode compensates position changes",Math.abs(shifted-aim[2])>.1);
        p.fieldDirectionDegrees=nominal;p.aimMode=AimMode.FIELD_DIRECTION;
        near("fixed field mode reproduces nominal aim",AutonShotSpot2026.aim(p,at,58.5,84)[2],aim[2]);
        near("fixed field mode ignores XY changes",AutonShotSpot2026.aim(p,new Pose(37,120,Math.toRadians(125)),58.5,84)[2],aim[2]);
        boolean bad=false;try {AutonShotSpot2026.aim(p,new Pose(58.5,84,0),58.5,84);}catch(IllegalArgumentException e){bad=true;}
        check("coincident aim target rejected",bad);
        p.rpm=Double.NaN;bad=false;try{p.validate();}catch(IllegalArgumentException e){bad=true;}
        check("invalid RPM rejected",bad);
    }
    private static void persistentProfiles() throws Exception {
        File folder=Files.createTempDirectory("auton-shot-spots-").toFile(),file=new File(folder,"profiles.json");
        Book source=defaults();check("no saved file gives explicit defaults",AutonShotSpotStore2026.load(file,source)==source);
        source.selected=Spot.FAR_FLOWER;source.profile().rpm=2975;source.profile().aimTrimDegrees=-1.25;
        source.profile().aimMode=AimMode.FIELD_DIRECTION;source.profile().fieldDirectionDegrees=286;
        source.customX=20;source.customY=100;source.customHeading=115;
        AutonShotSpotStore2026.save(file,source);
        Book restored=AutonShotSpotStore2026.load(file,defaults());
        check("selection survives restart",restored.selected==Spot.FAR_FLOWER);
        near("saved RPM",restored.profile().rpm,2975);near("saved aim trim",restored.profile().aimTrimDegrees,-1.25);
        check("saved aim mode",restored.profile().aimMode==AimMode.FIELD_DIRECTION);
        near("saved custom heading",restored.customHeading,115);
        source.profile().rpm=3000;AutonShotSpotStore2026.save(file,source);
        near("replacement file",AutonShotSpotStore2026.load(file,defaults()).profile().rpm,3000);
        check("test can simulate interrupted replacement",file.delete());
        near("backup recovered instead of silently defaulting",AutonShotSpotStore2026.load(file,defaults()).profile().rpm,2975);
        Files.write(file.toPath(),"{broken".getBytes(StandardCharsets.UTF_8));
        boolean bad=false;try{AutonShotSpotStore2026.load(file,defaults());}catch(IllegalArgumentException e){bad=e.getMessage().contains(file.toString());}
        check("bad saved file reports its path at Init",bad);
        for(File f:folder.listFiles())check("remove temporary file",f.delete());check("remove temporary folder",folder.delete());
    }
    private static void openingAndRunning() {
        Fake ports=new Fake();var session=new AutonShotSpotSession2026(ports,.75,200,0);
        Profile opening=defaults().profiles.get(Spot.OPENING.name());session.start(opening);
        check("opening remains stopped until requested",!ports.enabled);
        ports.rpm=500;ports.sample=1_000_000_000L;session.request(ports.sample);session.tick(ports.sample);
        check("opening waits for real coast-down",session.getPhase()==AutonShotSpotSession2026.Phase.WAITING_FOR_STOP&&!ports.enabled);
        ports.rpm=200;session.tick(ports.sample);
        check("coast-down crosses the startup entry threshold",!ports.enabled);
        ports.rpm=0;session.tick(2_000_000_000L);
        check("stale stopped sample cannot start spinup",!ports.enabled);
        ports.sample=2_000_000_000L;session.tick(ports.sample);
        check("fresh stopped sample starts spinup",ports.enabled&&session.getPhase()==AutonShotSpotSession2026.Phase.READYING);
        near("opening condition captures actual stopped RPM",session.initialRpm(),0);
        ports.rpm=3100;
        for(int i=1;i<=5;i++){ports.sample=2_000_000_000L+i*50_000_000L;session.tick(ports.sample);}
        check("fresh in-band dwell releases feed",ports.feeding&&ports.feeds==1);
        Profile edit=opening.copy();edit.rpm=3300;
        check("settings cannot change during feed",!session.setProfile(edit));
        check("requests cannot queue while active",!session.request(ports.sample));
        near("active snapshot stays fixed",session.aimProfile().rpm,3100);
        ports.feeding=false;session.tick(ports.sample+1_000_000_000L);
        check("opening stops wheel after each volley",!ports.enabled&&session.getPhase()==AutonShotSpotSession2026.Phase.LOADING);
        check("recorded completion",session.result().equals("FEED_TIMER_COMPLETE"));
        Profile running=defaults().profiles.get(Spot.FAR_SHOT.name());session.setProfile(running);
        check("running profile spins between volleys",ports.enabled);
        near("running target",ports.target,3150);
        session.request(4_000_000_000L);ports.rpm=3150;
        for(int i=0;i<=5;i++){ports.sample=4_000_000_000L+i*50_000_000L;session.tick(ports.sample);}
        check("running shot feeds once",ports.feeding&&ports.feeds==2);
        ports.feeding=false;session.tick(5_000_000_000L);
        check("running profile stays running",ports.enabled);
        check("edits reset repetition group",session.repetition()==1);
    }
    private static void faultAndStop() {
        Fake p=new Fake();p.rpm=2800;p.aligned=false;p.allowed=false;
        var s=new AutonShotSpotSession2026(p,.75,200,0);s.start(defaults().profiles.get(Spot.FAR_SHOT.name()));
        s.request(1_000_000_000L);p.sample=3_100_000_000L;s.tick(p.sample);
        check("RPM timeout reported",s.readiness().equals("TIMEOUT_FEED_ANYWAY"));
        p.sample=4_000_000_000L;s.tick(p.sample);
        check("turret/pose fault blocks feed despite timeout",p.feeds==0);
        p.allowed=true;s.tick(p.sample);
        check("servo-only fallback can proceed after bounded aim wait",p.feeds==1);
        check("aim timeout event retained",p.events.contains("AUTON_TURRET_AIM:TIMEOUT_FEED_ANYWAY"));
        s.stop();check("X cancels feed and stops wheel",!p.feeding&&!p.enabled&&s.getPhase()==AutonShotSpotSession2026.Phase.PAUSED);
        check("aborted trial logged",p.events.stream().anyMatch(x->x.startsWith("SPOT_TRIAL_ABORTED:")));
        s.resume();check("resume honors running mode",p.enabled);
        boolean bad=false;try{new AutonShotSpotSession2026(p,.75,0,0);}catch(IllegalArgumentException e){bad=true;}
        check("invalid coast-down threshold fails clearly",bad);
    }
    private static final class Fake implements AutonShotSpotSession2026.Ports {
        double rpm,target;long sample;boolean enabled,feeding,allowed=true,aligned=true;int feeds;
        List<String> events=new ArrayList<>();
        public void spin(double rpm){target=rpm;enabled=true;}public void stopWheel(){enabled=false;}
        public void stopCollection(){}public void startFeed(){feeding=true;feeds++;}public void cancelFeed(){feeding=false;}
        public boolean feedActive(){return feeding;}public String endReason(){return "FEED_TIMER_COMPLETE";}
        public boolean wheelEnabled(){return enabled;}public double measuredRpm(){return rpm;}public long sampleNanos(){return sample;}
        public boolean canShoot(){return allowed;}public boolean aligned(){return aligned;}
        public void event(String event,String note){events.add(event+":"+note);}
    }
    private static void triggerEdges() {
        Fake p=new Fake();var s=new AutonShotSpotSession2026(p,.75,200,0);
        s.start(defaults().profiles.get(Spot.FAR_SHOT.name()));
        s.latchTrigger(true);
        check("held before Play is not a new request",!s.trigger(1_000_000_000L,true,false));
        s.trigger(1_100_000_000L,false,false);
        check("fresh RT requests one trial",s.trigger(1_200_000_000L,true,false));
        for(int i=0;i<10;i++)check("holding RT never queues another",!s.trigger(1_300_000_000L+i*20_000_000L,true,false));
        s.stop();
        check("X while RT held cannot restart shooting",!s.trigger(2_000_000_000L,true,true));
        check("release interlock survives returning to idle",!s.trigger(2_100_000_000L,true,false));
        s.trigger(2_200_000_000L,false,false);
        check("next fresh RT can restart from pause",s.trigger(2_300_000_000L,true,false));
        check("exactly two requests accepted",s.trial()==2);
    }
    private static void same(String name,Pose expected,Pose actual,double heading) {
        near(name+" X",expected.getX(),actual.getX());near(name+" Y",expected.getY(),actual.getY());
        near(name+" heading",wrap(Math.toDegrees(expected.getHeading()-heading)),0);
    }
    private static void near(String name,double a,double b){check(name,Math.abs(a-b)<1e-8);}
    private static void check(String name,boolean ok){if(!ok)throw new AssertionError(name);checks++;}
}

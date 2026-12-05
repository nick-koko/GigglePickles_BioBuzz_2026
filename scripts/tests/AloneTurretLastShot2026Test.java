import java.lang.reflect.*;
import java.util.*;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.groups.CommandGroup;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.extensions.pedro.FollowPath;
import kotlin.jvm.functions.Function0;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.util.*;
import org.firstinspires.ftc.teamcode.util.HiveTipDecision2026.*;
import org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026.Face;

/** Fake-clock decisions plus production command integration, routes and Init selections. */
public final class AloneTurretLastShot2026Test {
    static int checks;
    static final long T=1_000_000_000L;
    public static void main(String[] args)throws Exception {
        decisions();controls();pathsAndSequence();adapter();
        System.out.println("Passed "+checks+" close-alone final-shot decision/route checks.");
    }
    static void decisions() {
        HiveTipDecision2026 d=new HiveTipDecision2026();
        check("initial idle",d.getResult()==Result.IDLE&&!d.isFinished());
        rejects("route unavailable before a decision",d::shouldShootLastFromFar);
        d.start(T,3.25,1,.25);d.update(at(.1),Observation.UP);d.update(at(1),Observation.UP);
        d.update(at(3.25),Observation.UP);
        check("still UP helps FAR",d.getResult()==Result.STILL_UP_AT_TIMEOUT&&d.shouldShootLastFromFar());
        d.update(at(4),Observation.DOWN);check("FAR choice remains latched",d.shouldShootLastFromFar());
        for(Observation loss:new Observation[]{Observation.DOWN,Observation.UNKNOWN}) {
            d.start(T,3.25,1,.25);d.update(at(.5),Observation.UP);d.update(at(1),Observation.UP);
            d.update(at(1.1),loss);d.update(at(1.349),loss);
            check("brief loss does not tip "+loss,d.isWaiting());
            d.update(at(1.351),loss);
            check("late sustained UP-to-loss selects CLOSE "+loss,d.getResult()==Result.TIPPED_DOWN&&!d.shouldShootLastFromFar());
            d.update(at(2),Observation.UP);check("CLOSE remains latched",!d.shouldShootLastFromFar());
        }
        for(Observation loss:new Observation[]{Observation.DOWN,Observation.UNKNOWN,Observation.UNAVAILABLE}) {
            d.start(T,3.25,1,.25);d.update(at(.33),loss);d.update(at(1.5),loss);d.update(at(3.25),loss);
            check("no UP can never prove a tip "+loss,d.shouldShootLastFromFar());
        }
        d.start(T,3.25,1,.25);d.update(at(.1),Observation.UP);d.update(at(.5),Observation.UNKNOWN);
        d.update(at(1.1),Observation.DOWN);d.update(at(3.25),Observation.DOWN);
        check("early disappearance cannot mature into a late tip",d.shouldShootLastFromFar());
        d.start(T,3.25,1,.25);d.update(at(1),Observation.UP);d.update(at(1.1),Observation.UNKNOWN);
        d.update(at(1.2),Observation.UP);d.update(at(1.3),Observation.DOWN);d.update(at(1.5),Observation.DOWN);
        check("reacquiring UP resets missing debounce",d.isWaiting());d.update(at(1.56),Observation.DOWN);
        check("later sustained loss can select CLOSE",!d.shouldShootLastFromFar());
        d.start(T,3.25,1,.25);d.update(at(1),Observation.UP);d.update(at(1.1),Observation.UNKNOWN);
        d.update(at(1.2),Observation.UNAVAILABLE);d.update(at(1.6),Observation.DOWN);d.update(at(3.25),Observation.DOWN);
        check("camera fault invalidates the transition baseline",d.shouldShootLastFromFar());
        d.start(T,3.25,1,.25);d.update(at(1),Observation.UP);d.update(at(3),Observation.UNKNOWN);d.update(at(3.25),Observation.DOWN);
        check("debounced transition at deadline selects CLOSE",!d.shouldShootLastFromFar());
        d.start(T,3.25,1,.25);d.update(at(3.1),Observation.UP);d.update(at(3.25),Observation.UNKNOWN);
        check("unconfirmed disappearance at deadline falls back FAR",d.shouldShootLastFromFar());
        d.start(T,0,0,0);d.update(T,Observation.UP);check("zero timeout supported",d.shouldShootLastFromFar());
        d.start(T,3.25);d.cancel(at(.1));d.update(at(4),Observation.DOWN);
        check("cancel cannot route or restart",d.getResult()==Result.CANCELLED&&!d.isFinished());
        rejects("cancelled result cannot change route",d::shouldShootLastFromFar);
        d.reset();check("reset removes previous evidence",d.getResult()==Result.IDLE&&d.getLastObservation()==Observation.UNKNOWN);
        for(double bad:new double[]{-1,Double.NaN,Double.POSITIVE_INFINITY}) {
            rejects("bad timeout rejected",()->d.start(T,bad));
            rejects("bad minimum rejected",()->d.start(T,3.25,bad,.25));
            rejects("bad debounce rejected",()->d.start(T,3.25,1,bad));
        }
        rejects("minimum cannot exceed timeout",()->d.start(T,.5,1,.25));
        d.start(T,3.25);rejects("nonmonotonic clock rejected",()->d.update(T-1,Observation.UP));
    }
    static long at(double seconds) { return T+Math.round(seconds*1e9); }
    static void controls()throws Exception {
        var a=new CloseShootingAloneWithTurret();
        check("Limelight defaults ON",(boolean)get(a,"useLimelight"));
        check("manual fallback defaults FAR",(boolean)get(a,"shootLastBallsFromFar"));
        select(a,false,false,false,true);check("down ignored while vision ON",(boolean)get(a,"shootLastBallsFromFar"));
        select(a,true,false,false,false);check("left disables and defaults FAR",!(boolean)get(a,"useLimelight")&&(boolean)get(a,"shootLastBallsFromFar"));
        select(a,false,false,false,true);check("manual down selects CLOSE",!(boolean)get(a,"shootLastBallsFromFar"));
        select(a,true,false,false,false);check("held left does not overwrite manual choice",!(boolean)get(a,"shootLastBallsFromFar"));
        select(a,false,false,true,false);check("manual up selects FAR",(boolean)get(a,"shootLastBallsFromFar"));
        select(a,false,false,false,true);select(a,false,true,false,false);check("right re-enables vision",(boolean)get(a,"useLimelight"));
        select(a,true,false,false,false);check("disabling again resets manual choice to FAR",(boolean)get(a,"shootLastBallsFromFar"));
        select(a,false,false,false,true);
        Command manual=(Command)invoke(a,"waitForFarHiveTipOrTimeout");manual.start();manual.update();manual.stop(false);
        check("manual mode skips camera and wait",manual.isDone()&&((HiveTipDecision2026)get(a,"lastShotHiveDecision")).getResult()==Result.IDLE);
        check("manual helper preserves CLOSE",!(boolean)get(a,"shootLastBallsFromFar"));
    }
    static void pathsAndSequence()throws Exception {
        var a=new CloseShootingAloneWithTurret();
        Path far=a.farShootingFromNearFlower(),park=a.parkingFromFar();
        same("last FAR starts at near flower",far.getPoint(0),a.flowerNearFromFar().getPoint(1));
        same("last FAR reuses shooting location",far.getPoint(1),a.farShootingFromFlower().getPoint(1));
        heading("last FAR starts at pickup heading",far.getHeadingGoal(0),Math.PI);
        heading("last FAR ends rear-facing",far.getHeadingGoal(1),Math.toRadians(117));
        same("FAR shot joins parking",far.getPoint(1),park.getPoint(0));
        same("both plans park in same box",park.getPoint(1),a.parking().getPoint(1));
        heading("FAR parking begins without heading jump",far.getHeadingGoal(1),park.getHeadingGoal(0));
        heading("FAR parking ends at existing heading",park.getHeadingGoal(1),a.parking().getHeadingGoal(1));
        List<Pose> outward=a.flowerNearFromFar().getControlPoints(),back=far.getControlPoints();
        same("reverse corridor control 1",back.get(1),outward.get(2));same("reverse corridor control 2",back.get(2),outward.get(1));
        for(Path p:new Path[]{far,park})for(int i=0;i<=100;i++){
            Pose point=p.getPoint(i/100.);check("finite on-field added route",Double.isFinite(point.getX())&&Double.isFinite(point.getY())&&point.getX()>=0&&point.getX()<=144&&point.getY()>=0&&point.getY()<=144);
            check("finite route heading",Double.isFinite(p.getHeadingGoal(i/100.)));
        }
        Pose shot=far.getPoint(1);double bearing=Math.atan2(AutonomousShooterRpm2026.shotMapAimY(shot)-shot.getY(),AutonomousShooterRpm2026.shotMapAimX(shot)-shot.getX());
        double relative=Math.toDegrees(wrap(bearing-far.getHeadingGoal(1)-Math.toRadians(TurretSubsystem2026.ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES)));
        check("FAR goal within turret range",relative>=TurretSubsystem2026.MIN_ANGLE_DEGREES&&relative<=TurretSubsystem2026.MAX_ANGLE_DEGREES);
        Map<String,Path> paths=new LinkedHashMap<>();
        paths.put("gardenPath",a.gardenintakeFromClose());paths.put("gardenBackupPath",a.gardenBackup());paths.put("gardenReturnPath",a.gardenReturn());paths.put("gardenToFarPath",a.gardenToFarShooting());
        paths.put("flowerFarPath",a.flowerFar());paths.put("farReturnPath",a.farShootingFromFlower());paths.put("flowerNearPath",a.flowerNearFromFar());paths.put("closeReturnPath",a.closeShootingFromFlower());paths.put("parkingPath",a.parking());paths.put("lastFarReturnPath",far);paths.put("parkingFromFarPath",park);
        for(var e:paths.entrySet())set(a,e.getKey(),new PathChain(e.getValue()));
        Command[] sequence=((CommandGroup)invoke(a,"autonomousSequence")).getCommands();
        int decision=-1;for(int i=0;i<sequence.length;i++)if(sequence[i].name().equals("Choose final shot after second far volley"))decision=i;
        check("exactly placed post-volley helper",decision>=0);
        int farReturn=-1,nearPickup=-1;for(int i=0;i<sequence.length;i++){
            if(containsPath(sequence[i],(PathChain)get(a,"farReturnPath")))farReturn=i;
            if(containsPath(sequence[i],(PathChain)get(a,"flowerNearPath")))nearPickup=i;
        }
        check("check after far-flower return and before near pickup",farReturn<decision&&decision<nearPickup);
        int branchCount=0;for(Command step:sequence)if(step instanceof IfElseCommand){
            branchCount++;
            @SuppressWarnings("unchecked") Function0<Boolean> condition=(Function0<Boolean>)get(step,"condition");
            set(a,"shootLastBallsFromFar",true);check("late branch sees FAR",condition.invoke());
            set(a,"shootLastBallsFromFar",false);check("same constructed branch sees later CLOSE",!condition.invoke());
        }
        check("both final return and park choose at runtime",branchCount==2);
    }
    static void adapter()throws Exception {
        boolean led=LEDControlSubsystem2026.STAGE_PULSES_ENABLED;
        double timeout=CloseShootingAloneWithTurret.LAST_SHOT_HIVE_TIP_TIMEOUT_SECONDS;
        double minimum=CloseShootingAloneWithTurret.LAST_SHOT_HIVE_MIN_UP_SECONDS;
        GlobalRobotData.COLOR alliance=GlobalRobotData.allianceSide;
        try {
            LEDControlSubsystem2026.STAGE_PULSES_ENABLED=false;GlobalRobotData.allianceSide=GlobalRobotData.COLOR.RED;
            var a=new CloseShootingAloneWithTurret();ShotSequenceController2026 shot=(ShotSequenceController2026)get(a,"shotSequence");
            set(shot,"active",true);Command c=(Command)invoke(a,"waitForFarHiveTipOrTimeout");c.start();c.update();
            check("decision timer does not start during trailing feed",((HiveTipDecision2026)get(a,"lastShotHiveDecision")).getResult()==Result.IDLE);
            c.stop(true);set(shot,"active",false);c.update();check("cancel before feed ends cannot start timer",((HiveTipDecision2026)get(a,"lastShotHiveDecision")).getResult()==Result.IDLE);
            for(int balls:new int[]{0,3,4,7}) {
                a=new CloseShootingAloneWithTurret();set(a,"farBallsFed",balls);set(a,"shootLastBallsFromFar",false);
                c=(Command)invoke(a,"waitForFarHiveTipOrTimeout");c.start();
                check("short FAR loads skip vision immediately "+balls,c.isDone()&&(boolean)get(a,"shootLastBallsFromFar"));
                check("short load does not start vision timer",((HiveTipDecision2026)get(a,"lastShotHiveDecision")).getResult()==Result.IDLE);
            }
            // Exercise production completion callbacks: only normal, fed loads contribute, each capped at four.
            a=new CloseShootingAloneWithTurret();shot=(ShotSequenceController2026)get(a,"shotSequence");
            set(shot,"feedStartNanos",1L);set(shot,"endReason","FEED_TIMER_COMPLETE");set(shot,"startBallCount",3);
            invoke(a,"recordFarVolley");check("first FAR completion counts loaded balls",(int)get(a,"farBallsFed")==3);
            set(shot,"startBallCount",4);invoke(a,"recordFarVolley");check("two partial loads remain below eight",(int)get(a,"farBallsFed")==7);
            set(shot,"endReason","CANCELLED");invoke(a,"recordFarVolley");check("cancelled feed does not add balls",(int)get(a,"farBallsFed")==7);
            a=new CloseShootingAloneWithTurret();shot=(ShotSequenceController2026)get(a,"shotSequence");
            set(shot,"feedStartNanos",1L);set(shot,"endReason","FEED_TIMER_COMPLETE");set(shot,"startBallCount",4);
            invoke(a,"recordFarVolley");invoke(a,"recordFarVolley");check("two full loads enable vision",(int)get(a,"farBallsFed")==8);
            check("feed completion time captured",(long)get(a,"lastFarFeedCompletedNanos")>0);
            for(String kind:new String[]{"UP","DOWN","MISSING","STALE","WRONG_FACE","PENDING"}){
                fixture(kind);a=new CloseShootingAloneWithTurret();
                CloseShootingAloneWithTurret.LAST_SHOT_HIVE_TIP_TIMEOUT_SECONDS=kind.equals("PENDING")?10:0;
                CloseShootingAloneWithTurret.LAST_SHOT_HIVE_MIN_UP_SECONDS=0;
                set(a,"farBallsFed",8);set(a,"lastFarFeedCompletedNanos",System.nanoTime());
                c=(Command)invoke(a,"waitForFarHiveTipOrTimeout");c.start();c.update();
                HiveTipDecision2026 gate=(HiveTipDecision2026)get(a,"lastShotHiveDecision");
                if(kind.equals("PENDING")){
                    check("clear-view assertion exists only during observation",HiveVisionSubsystem2026.INSTANCE.isClearHiveView());
                    c.stop(true);check("interrupt cancels decision",gate.getResult()==Result.CANCELLED);
                    check("interrupt clears view",!HiveVisionSubsystem2026.INSTANCE.isClearHiveView());continue;
                }
                check("adapter completes "+kind,c.isDone());
                check("adapter selects route from fresh FAR evidence "+kind,(boolean)get(a,"shootLastBallsFromFar"));
                check("adapter clears view after decision "+kind,!HiveVisionSubsystem2026.INSTANCE.isClearHiveView());
                check("stale/wrong face cannot masquerade as a tip "+kind,!(kind.equals("STALE")||kind.equals("WRONG_FACE"))||gate.getResult()==Result.UNKNOWN_AT_TIMEOUT);
                c.stop(false);
            }
        } finally {LEDControlSubsystem2026.STAGE_PULSES_ENABLED=led;CloseShootingAloneWithTurret.LAST_SHOT_HIVE_TIP_TIMEOUT_SECONDS=timeout;CloseShootingAloneWithTurret.LAST_SHOT_HIVE_MIN_UP_SECONDS=minimum;GlobalRobotData.allianceSide=alliance;}
    }
    static void fixture(String kind)throws Exception {
        HiveVisionSubsystem2026 v=HiveVisionSubsystem2026.INSTANCE;long now=System.nanoTime();
        HiveVisionTracker2026 tracker=new HiveVisionTracker2026(0,2,250,.25);
        if(kind.equals("DOWN")||kind.equals("MISSING")){
            tracker.update(now-400_000_000L,true,0,1,false,kind.equals("DOWN"));tracker.update(now,true,0,2,false,kind.equals("DOWN"));
        }else{
            tracker.update(now-30_000_000L,true,0,1,true,false);tracker.update(now,true,0,2,true,false);
        }
        set(v,"tracker",tracker);set(v,"trackedAlliance",GlobalRobotData.COLOR.RED);set(v,"currentFace",kind.equals("WRONG_FACE")?Face.NEAR:Face.FAR);
        set(v,"tagId",kind.equals("DOWN")||kind.equals("MISSING")?-1:34);
        set(v,"lastAcceptedFrameNanos",kind.equals("STALE")?now-1_000_000_000L:now);set(v,"clearHiveView",false);
        set(v,"state",kind.equals("DOWN")?HiveVisionSubsystem2026.HiveState.DOWN:kind.equals("MISSING")?HiveVisionSubsystem2026.HiveState.UNKNOWN:HiveVisionSubsystem2026.HiveState.UP);
        var obs=v.getCurrentTipObservation(Face.FAR);
        check("camera adapter distinguishes usable absence "+kind,
                obs==(kind.equals("STALE")||kind.equals("WRONG_FACE")?Observation.UNAVAILABLE:
                      kind.equals("DOWN")||kind.equals("MISSING")?Observation.UNKNOWN:Observation.UP));
        @SuppressWarnings("unchecked") Map<GlobalRobotData.COLOR,HiveFaceHistory2026> history=(Map<GlobalRobotData.COLOR,HiveFaceHistory2026>)get(v,"faceHistory");
        history.put(GlobalRobotData.COLOR.RED,new HiveFaceHistory2026());
    }
    static boolean containsPath(Command c,PathChain path)throws Exception {
        if(c instanceof FollowPath)return get(c,"path")==path;
        if(c instanceof CommandGroup){for(Command child:((CommandGroup)c).getCommands())if(containsPath(child,path))return true;}
        else for(Field f:c.getClass().getDeclaredFields())if(Command.class.isAssignableFrom(f.getType())){f.setAccessible(true);Command child=(Command)f.get(c);if(child!=null&&containsPath(child,path))return true;}
        return false;
    }
    static void select(Object a,boolean left,boolean right,boolean up,boolean down)throws Exception {Method m=a.getClass().getDeclaredMethod("updatePlanSelections",boolean.class,boolean.class,boolean.class,boolean.class);m.setAccessible(true);m.invoke(a,left,right,up,down);}
    static Object invoke(Object a,String name)throws Exception {Method m=a.getClass().getDeclaredMethod(name);m.setAccessible(true);return m.invoke(a);}
    static Object get(Object a,String name)throws Exception {Field f=a.getClass().getDeclaredField(name);f.setAccessible(true);return f.get(a);}
    static void set(Object a,String name,Object value)throws Exception {Field f=a.getClass().getDeclaredField(name);f.setAccessible(true);f.set(a,value);}
    static double wrap(double x){return Math.atan2(Math.sin(x),Math.cos(x));}
    static void heading(String label,double x,double y){check(label,Math.abs(wrap(x-y))<1e-7);}
    static void same(String label,Pose x,Pose y){check(label,Math.hypot(x.getX()-y.getX(),x.getY()-y.getY())<1e-7);}
    static void rejects(String label,Runnable r){boolean rejected=false;try{r.run();}catch(IllegalStateException|IllegalArgumentException e){rejected=true;}check(label,rejected);}
    static void check(String label,boolean condition){checks++;if(!condition)throw new AssertionError(label);}
}


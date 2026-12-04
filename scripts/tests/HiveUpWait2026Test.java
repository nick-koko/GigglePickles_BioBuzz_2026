import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.List;
import dev.nextftc.core.commands.Command;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.pedroPathing.CloseWithPartnerWithTurret;
import org.firstinspires.ftc.teamcode.pedroPathing.FarWithPartnerWithTurret;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem2026.HiveState;
import org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026.Face;
import org.firstinspires.ftc.teamcode.util.HiveUpWait2026;
import org.firstinspires.ftc.teamcode.util.HiveUpWait2026.Observation;
import org.firstinspires.ftc.teamcode.util.HiveUpWait2026.Result;
import org.firstinspires.ftc.teamcode.util.HiveVisionTracker2026;

/** Fake-clock wait cases plus the actual cached-vision/NextFTC command adapter. No camera I/O. */
public final class HiveUpWait2026Test {
    private static final long T=10_000_000_000L;
    private static int checks;
    private static long at(double seconds) { return T+(long)(seconds*1e9); }
    public static void main(String[] args) throws Exception {
        settlingAndReset();
        referenceClocks();
        timeoutGrace();
        disableCancelAndValidation();
        adapterAndFreshness();
        optionalHook();
        System.out.println("Passed "+checks+" optional hive-wait checks.");
    }

    private static void settlingAndReset() {
        HiveUpWait2026 w=new HiveUpWait2026();w.start(T,T,10,.3,true);
        w.update(at(1),Observation.UP,at(1));
        check("first sighting does not release",w.isWaiting());
        w.update(at(1.299),Observation.UP,at(1));
        check("settling period must finish",w.isWaiting());
        w.update(at(1.301),Observation.UP,at(1));
        check("settled vision releases before timer",w.getResult()==Result.VISION_UP_SETTLED);
        w.update(at(11),Observation.DOWN,0);
        check("result and evidence freeze for later routing",w.getResult()==Result.VISION_UP_SETTLED && w.getLastObservation()==Observation.UP);
        w.start(T,T,10,.3,true);w.update(at(.2),Observation.UP,at(.1));
        w.update(at(.3),Observation.UNKNOWN,0);
        close("tag loss clears settling",0,w.getContinuousUpSeconds());
        w.update(at(.5),Observation.UP,at(.5));w.update(at(.799),Observation.UP,at(.5));
        check("reappearance starts a new settling window",w.isWaiting());
        w.update(at(.801),Observation.UP,at(.5));
        check("new continuous UP window can release",w.getResult()==Result.VISION_UP_SETTLED);
        w.start(T,T,10,.3,true);w.update(at(1),Observation.UP,at(2));
        check("invalid future evidence is not used",w.isWaiting() && w.getLastObservation()==Observation.UNKNOWN);
    }

    private static void referenceClocks() {
        HiveUpWait2026 w=new HiveUpWait2026();
        w.start(at(8),T,10,.3,true);w.update(at(8),Observation.UNKNOWN,0);
        check("clock can start at Play before command entry",w.isWaiting());
        w.update(at(10),Observation.UNKNOWN,0);
        check("timeout retains original event reference",w.getResult()==Result.TIMED_OUT);
        close("only actual stationary wait counted",2,w.getWaitElapsedSeconds());
        close("full elapsed since reference retained",10,w.getReferenceElapsedSeconds());
        w.start(at(12),T,10,.3,true);w.update(at(12),Observation.UNKNOWN,0);
        check("arriving after timer needs no extra wait",w.getResult()==Result.TIMED_OUT);
        w.start(at(5),at(2),10,.3,true);w.update(at(5),Observation.UP,at(3));
        check("fresh continuous approach evidence avoids an extra delay",w.getResult()==Result.VISION_UP_SETTLED);
        w.start(at(2.1),at(2),10,.3,true);w.update(at(2.1),Observation.UP,at(.1));
        check("pre-reference UP cannot satisfy settling by itself",w.isWaiting());
        close("preload/Play anchor clips older observations",.1,w.getContinuousUpSeconds());
        w.update(at(2.301),Observation.UP,at(.1));
        check("post-reference dwell can complete",w.getResult()==Result.VISION_UP_SETTLED);
        w.start(T,T,1,.3,true);w.update(at(1),Observation.DOWN,0);
        check("fresh DOWN is preserved at timeout",w.getResult()==Result.TIMED_OUT && w.getLastObservation()==Observation.DOWN);
        w.start(T,T,1,.3,true);w.update(at(1),Observation.UNKNOWN,0);
        check("unknown camera timeout remains distinct from DOWN",w.getResult()==Result.TIMED_OUT && w.getLastObservation()==Observation.UNKNOWN);
    }

    private static void timeoutGrace() {
        HiveUpWait2026 w=new HiveUpWait2026();w.start(T,T,10,.3,true);
        w.update(at(9.9),Observation.UP,at(9.9));w.update(at(10),Observation.UP,at(9.9));
        check("deadline cannot immediately bypass a just-seen tip",w.isWaiting());
        w.update(at(10.201),Observation.UP,at(9.9));
        check("late tip finishes short settling delay",w.getResult()==Result.VISION_UP_SETTLED);
        w.start(at(12),T,10,.3,true);w.update(at(12),Observation.UP,at(12));
        check("late arrival with a just-seen tip still settles",w.isWaiting());
        w.update(at(12.301),Observation.UP,at(12));
        check("late-arrival settling remains bounded",w.getResult()==Result.VISION_UP_SETTLED);
        w.start(T,T,10,.3,true);w.update(at(10),Observation.UP,at(10));
        w.update(at(10.299),Observation.UP,at(10.25));
        check("changing evidence gets only original grace budget",w.isWaiting());
        w.update(at(10.301),Observation.UP,at(10.25));
        check("flapping evidence cannot renew timeout indefinitely",w.getResult()==Result.TIMED_OUT && w.hasSeenConfirmedUp());
        w.start(T,T,10,.3,true);w.update(at(10),Observation.UP,at(10));
        w.update(at(10.1),Observation.UNKNOWN,0);
        check("stale/lost evidence falls back without hanging",w.getResult()==Result.TIMED_OUT);
    }

    private static void disableCancelAndValidation() {
        HiveUpWait2026 w=new HiveUpWait2026();w.start(T,T,2,.3,false);
        w.update(at(1),Observation.UP,T);
        check("vision can be disabled per wait",w.isWaiting());
        w.update(at(2),Observation.UP,T);
        check("disabled vision uses timer with evidence still recorded",w.getResult()==Result.TIMED_OUT && w.hasSeenConfirmedUp());
        w.start(T,T,10,.3,true);w.cancel(at(1));w.update(at(20),Observation.UP,T);
        check("cancel never becomes timeout or vision success",w.getResult()==Result.CANCELLED);
        w.reset();w.cancel(T);check("unused gate remains inactive",w.getResult()==Result.IDLE && !w.isFinished());
        for(double bad:new double[]{-1,Double.NaN,Double.POSITIVE_INFINITY}) {
            rejects("bad timeout rejected",()->HiveUpWait2026.validateSettings(bad,.3));
            rejects("bad settling delay rejected",()->HiveUpWait2026.validateSettings(10,bad));
        }
        HiveUpWait2026.validateSettings(0,0);w.start(T,T,0,0,true);w.update(T,Observation.UP,T);
        check("zero-delay configuration supported",w.getResult()==Result.VISION_UP_SETTLED);
        rejects("future reference rejected",()->w.start(T,at(1),10,.3,true));
    }

    private static void adapterAndFreshness() throws Exception {
        GlobalRobotData.COLOR original=GlobalRobotData.allianceSide;
        try {
            GlobalRobotData.allianceSide=GlobalRobotData.COLOR.RED;
            Fixture f=new Fixture();
            check("cached positive observation is confirmed",f.vision.getCurrentConfirmedState(Face.NEAR)==HiveState.UP);
            List<String> log=new ArrayList<>();HiveUpWait2026 wait=new HiveUpWait2026();
            long origin=System.nanoTime()-2_000_000_000L;
            Command c=f.vision.waitForUpOrTimeout("close",wait,Face.NEAR,()->origin,()->10,()->.3,()->true,
                    (event,note)->log.add(event+" "+note));
            check("factory is passive until command starts",wait.getResult()==Result.IDLE && log.isEmpty());
            c.start();check("approach evidence releases actual command",c.isDone() && wait.getResult()==Result.VISION_UP_SETTLED);
            c.update();c.stop(false);
            check("start/end logged once",log.size()==2 && log.get(0).startsWith("HIVE_WAIT_START") && log.get(1).startsWith("HIVE_WAIT_END"));
            check("log captures reason, face and reference",log.get(1).contains("VISION_UP_SETTLED") && log.get(1).contains("face=NEAR"));

            check("other physical face cannot authorize release",f.vision.getCurrentConfirmedState(Face.FAR)==HiveState.UNKNOWN);
            set(f.vision,"lastAcceptedFrameNanos",System.nanoTime()-1_000_000_000L);
            check("cached UP after a long loop stall is stale",f.vision.getCurrentConfirmedState(Face.NEAR)==HiveState.UNKNOWN);
            check("stale continuous window cannot authorize shooting",f.vision.getConfirmedUpSinceNanos(Face.NEAR)==0);
            HiveUpWait2026 stale=new HiveUpWait2026();
            f.vision.waitForUpOrTimeout("stale",stale,Face.NEAR,()->origin,()->0,()->.3,()->true,(e,n)->{}).start();
            check("stale camera uses timeout",stale.getResult()==Result.TIMED_OUT && stale.getLastObservation()==Observation.UNKNOWN);

            f=new Fixture();long now=System.nanoTime();f.tracker.update(now,true,0,4,false,false);
            set(f.vision,"lastAcceptedFrameNanos",now);
            check("existing state still has miss debounce",f.vision.isOurSideUp());
            check("fresh wait API excludes that held UP state",f.vision.getCurrentConfirmedState(Face.NEAR)==HiveState.UNKNOWN);
            check("tag miss immediately invalidates settling evidence",f.vision.getConfirmedUpSinceNanos(Face.NEAR)==0);

            f=new Fixture();now=System.nanoTime();f.tracker.resetDetection();
            f.tracker.update(now-400_000_000L,true,0,4,false,true);
            f.tracker.update(now,true,0,5,false,true);
            set(f.vision,"state",HiveState.DOWN);set(f.vision,"clearHiveView",true);set(f.vision,"lastAcceptedFrameNanos",now);
            check("DOWN requires a confirmed clear view",f.vision.getCurrentConfirmedState(Face.NEAR)==HiveState.DOWN);
            set(f.vision,"clearHiveView",false);
            check("removing view assertion immediately removes DOWN evidence",f.vision.getCurrentConfirmedState(Face.NEAR)==HiveState.UNKNOWN);
            GlobalRobotData.allianceSide=GlobalRobotData.COLOR.BLUE;
            check("alliance switch invalidates old observation immediately",f.vision.getCurrentConfirmedState(Face.NEAR)==HiveState.UNKNOWN);
            GlobalRobotData.allianceSide=GlobalRobotData.COLOR.RED;

            f=new Fixture();f.tracker.resetDetection();set(f.vision,"state",HiveState.UNKNOWN);
            HiveUpWait2026 pending=new HiveUpWait2026();int[] reads=new int[3];log.clear();
            Command pendingCommand=f.vision.waitForUpOrTimeout("pending",pending,Face.NEAR,()->origin,
                    ()->{reads[0]++;return 10;},()->{reads[1]++;return .3;},()->{reads[2]++;return true;},
                    (e,n)->log.add(e));
            pendingCommand.start();pendingCommand.update();pendingCommand.update();
            check("settings captured once per wait",reads[0]==1 && reads[1]==1 && reads[2]==1);
            pendingCommand.stop(true);pendingCommand.update();
            check("command interruption cancels and logs exactly once",pending.getResult()==Result.CANCELLED && log.size()==2);
            final Fixture badReference=f;
            rejects("missing dynamic clock anchor fails clearly",()->badReference.vision.waitForUpOrTimeout(
                    "bad",new HiveUpWait2026(),Face.NEAR,()->0L,()->10,()->.3,()->true,(e,n)->{}).start());
        } finally {GlobalRobotData.allianceSide=original;}
    }

    private static void optionalHook() throws Exception {
        for (Object auto : new Object[]{new CloseWithPartnerWithTurret(),new FarWithPartnerWithTurret()}) {
            Method helper=auto.getClass().getDeclaredMethod("waitForHiveUpOrPartnerTimeout");helper.setAccessible(true);
            check("drop-in helper is available in " + auto.getClass().getSimpleName(),helper.invoke(auto) instanceof Command);
            Field gate=auto.getClass().getDeclaredField(auto instanceof FarWithPartnerWithTurret ? "farHiveWait" : "partnerHiveWait");gate.setAccessible(true);
            check("unused helper does not arm or change the sequence",((HiveUpWait2026)gate.get(auto)).getResult()==Result.IDLE);
        }
    }

    private static final class Fixture {
        final HiveVisionSubsystem2026 vision;
        final HiveVisionTracker2026 tracker=new HiveVisionTracker2026(0,2,250,.25);
        Fixture() throws Exception {
            Constructor<HiveVisionSubsystem2026> constructor=HiveVisionSubsystem2026.class.getDeclaredConstructor();constructor.setAccessible(true);
            vision=constructor.newInstance();long now=System.nanoTime();
            tracker.update(now-60_000_000L,true,0,1,true,false);
            tracker.update(now-30_000_000L,true,0,2,true,false);
            tracker.update(now,true,0,3,true,false);
            set(vision,"tracker",tracker);set(vision,"trackedAlliance",GlobalRobotData.COLOR.RED);
            set(vision,"currentFace",Face.NEAR);set(vision,"state",HiveState.UP);
            set(vision,"lastAcceptedFrameNanos",now);set(vision,"confirmedUpSinceNanos",now-500_000_000L);
        }
    }
    private static void set(Object target,String name,Object value)throws Exception {
        Field f=target.getClass().getDeclaredField(name);f.setAccessible(true);f.set(target,value);
    }
    private static void rejects(String label,Runnable action) {
        boolean rejected=false;try{action.run();}catch(IllegalArgumentException|IllegalStateException expected){rejected=true;}
        check(label,rejected);
    }
    private static void close(String label,double a,double b){check(label,Math.abs(a-b)<1e-8);}
    private static void check(String label,boolean condition){checks++;if(!condition)throw new AssertionError(label);}
}

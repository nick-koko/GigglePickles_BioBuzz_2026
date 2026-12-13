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
        confirmationDefaults();
        settlingAndReset();
        referenceClocks();
        timeoutGrace();
        snapshotDeadline();
        snapshotUpGrace();
        referencedUpGrace();
        absoluteHelpDeadline();
        disableCancelAndValidation();
        adapterAndFreshness();
        optionalHook();
        automaticPartnerHelp();
        farCloseFlowerRouting();
        farOpeningAdapters();
        System.out.println("Passed "+checks+" optional hive-wait checks.");
    }

    private static void confirmationDefaults() {
        close("Alone confirms UP for 100ms",org.firstinspires.ftc.teamcode.pedroPathing.CloseShootingAloneWithTurret.LAST_SHOT_CLOSE_HIVE_UP_SETTLE_SECONDS,.1);
        close("Close Partner confirms UP for 100ms",CloseWithPartnerWithTurret.HIVE_UP_SETTLE_SECONDS,.1);
        close("Far Partner opening confirms UP for 100ms",FarWithPartnerWithTurret.HIVE_UP_SETTLE_SECONDS,.1);
        close("Far Partner Close check confirms UP for 100ms",FarWithPartnerWithTurret.CLOSE_HIVE_UP_SETTLE_SECONDS,.1);
        close("Shoot-once Far opening confirms UP for 100ms",org.firstinspires.ftc.teamcode.pedroPathing.CloseWithPartnerShootingOnlyOnceWithTurret.FAR_PARTNER_HIVE_UP_SETTLE_SECONDS,.1);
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

    private static void snapshotDeadline() {
        HiveUpWait2026 w=new HiveUpWait2026();
        w.startSnapshotCheck(T,.5,.3);w.update(T,Observation.UP,at(-1));
        check("snapshot uses fresh settled approach UP immediately",w.getResult()==Result.VISION_UP_SETTLED);
        w.startSnapshotCheck(T,.5,.3);w.update(at(.1),Observation.UP,at(.1));w.update(at(.401),Observation.UP,at(.1));
        check("snapshot settles new UP within the window",w.getResult()==Result.VISION_UP_SETTLED);
        w.startSnapshotCheck(T,.5,.3);w.update(at(.4),Observation.UP,at(.4));w.update(at(.5),Observation.UP,at(.4));
        check("snapshot does not extend timeout for a late tip",w.getResult()==Result.TIMED_OUT);
        w.startSnapshotCheck(T,.5,.3);w.update(at(.7),Observation.UP,at(.4));
        check("late loop cannot accept UP that settled after deadline",w.getResult()==Result.TIMED_OUT);
        w.startSnapshotCheck(T,.5,.3);w.update(at(.51),Observation.UP,at(.1));
        check("late loop can accept continuously fresh UP settled before deadline",w.getResult()==Result.VISION_UP_SETTLED);
        for(Observation o:new Observation[]{Observation.DOWN,Observation.UNKNOWN}) {
            w.startSnapshotCheck(T,.5,.3);w.update(at(.5),o,0);
            check("no positive evidence times out snapshot "+o,w.getResult()==Result.TIMED_OUT);
        }
        w.startSnapshotCheck(T,.5,.3);w.update(at(.1),Observation.UP,at(.1));w.update(at(.2),Observation.UNKNOWN,0);
        w.update(at(.3),Observation.UP,at(.3));w.update(at(.5),Observation.UP,at(.3));
        check("snapshot flicker cannot extend deadline",w.getResult()==Result.TIMED_OUT);
    }

    private static void snapshotUpGrace() {
        HiveUpWait2026 w=new HiveUpWait2026();
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(T,Observation.UP,at(-1));
        check("grace mode accepts settled approach evidence immediately",w.getResult()==Result.VISION_UP_SETTLED);
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.05),Observation.UP,at(.05));
        w.update(at(.151),Observation.UP,at(.05));
        check("100ms confirmation releases without waiting for timeout",w.getResult()==Result.VISION_UP_SETTLED);

        // Dec 8 18:56 decision: UP had been continuous for 266.7ms, but old 300ms rule failed.
        w.startSnapshotCheck(T,.5,.3);w.update(at(.518877968),Observation.UP,at(.252170067));
        check("old policy reproduces logged false fallback",w.getResult()==Result.TIMED_OUT);
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.518877968),Observation.UP,at(.252170067));
        check("new policy accepts the logged continuous UP interval",w.getResult()==Result.VISION_UP_SETTLED);

        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.49),Observation.UP,at(.49));
        w.update(at(.51),Observation.UP,at(.49));check("confirmed late UP earns remaining grace",w.isWaiting());
        w.update(at(.589),Observation.UP,at(.49));check("grace still requires full confirmation",w.isWaiting());
        w.update(at(.591),Observation.UP,at(.49));check("same streak completes within grace",w.getResult()==Result.VISION_UP_SETTLED);
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.5),Observation.UP,at(.5));
        w.update(at(.601),Observation.UP,at(.5));
        check("UP confirmed at deadline gets at most 100ms",w.getResult()==Result.VISION_UP_SETTLED);
        for(Observation lost:new Observation[]{Observation.UNKNOWN,Observation.DOWN}) {
            w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.5),Observation.UP,at(.49));
            w.update(at(.52),lost,0);
            check("lost/stale confirmation immediately ends grace "+lost,w.getResult()==Result.TIMED_OUT);
            w.update(at(.7),Observation.UP,at(.53));
            check("reacquisition cannot revive a fallback "+lost,w.getResult()==Result.TIMED_OUT);
        }
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.5),Observation.UP,at(.49));
        w.update(at(.53),Observation.UP,at(.51));
        check("streak restart between command polls cannot renew grace",w.getResult()==Result.TIMED_OUT);
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.51),Observation.UP,at(.505));
        check("first UP confirmation after deadline cannot earn grace",w.getResult()==Result.TIMED_OUT);
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.5),Observation.UP,0);
        check("UP without confirmed-frame timestamp cannot earn grace",w.getResult()==Result.TIMED_OUT);
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.5),Observation.UNKNOWN,0);
        check("no UP still falls back at 500ms",w.getResult()==Result.TIMED_OUT);
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.update(at(.5),Observation.UP,at(.49));w.cancel(at(.52));
        w.update(at(.7),Observation.UP,at(.49));check("cancel freezes grace wait",w.getResult()==Result.CANCELLED);
        w.startSnapshotCheckWithUpGrace(T,.5,.1);w.startSnapshotCheck(T,.5,.1);
        w.update(at(.5),Observation.UP,at(.49));check("ordinary snapshot remains hard after restart",w.getResult()==Result.TIMED_OUT);
        w.startSnapshotCheckWithUpGrace(T,.5,.1);
        check("logging identifies optional UP grace",w.describe().contains("up_grace=true"));
    }

    private static void referencedUpGrace() {
        HiveUpWait2026 w=new HiveUpWait2026();
        w.startDeadlineCheckWithUpGrace(at(20),T,24,.1,true);
        w.update(at(23.98),Observation.UP,at(23.98));w.update(at(24.01),Observation.UP,at(23.98));
        check("Play-reference deadline grants only pending UP confirmation",w.isWaiting());
        close("reference remains Play, not command arrival",24.01,w.getReferenceElapsedSeconds());
        w.update(at(24.081),Observation.UP,at(23.98));
        check("same confirmed UP finishes short Play-reference grace",w.getResult()==Result.VISION_UP_SETTLED);
        w.startDeadlineCheckWithUpGrace(at(8),T,10,.1,false);
        w.update(at(9),Observation.UP,at(1));check("disabled vision cannot release clocked grace wait early",w.isWaiting());
        w.update(at(10),Observation.UP,at(1));check("disabled vision has no grace or vision authorization",w.getResult()==Result.TIMED_OUT);
        w.startDeadlineCheckWithUpGrace(at(12),T,10,.1,true);w.update(at(12),Observation.UP,at(12));
        check("late-arriving first confirmation cannot extend existing deadline",w.getResult()==Result.TIMED_OUT);
    }

    private static void absoluteHelpDeadline() {
        HiveUpWait2026 w=new HiveUpWait2026();
        w.startDeadlineCheck(at(8),T,24,.3);w.update(at(23.99),Observation.UNKNOWN,0);
        check("automatic help does not trigger before 24 since Play",w.isWaiting());
        w.update(at(24),Observation.UNKNOWN,0);
        check("automatic help times out at Play+24, not arrival+24",w.getResult()==Result.TIMED_OUT);
        close("only actual time at shooting spot counted",16,w.getWaitElapsedSeconds());
        w.startDeadlineCheck(at(8),T,24,.3);w.update(at(23.9),Observation.UP,at(23.9));w.update(at(24),Observation.UP,at(23.9));
        check("late first UP does not add grace beyond 24",w.getResult()==Result.TIMED_OUT);
        w.startDeadlineCheck(at(24.02),T,24,.3);w.update(at(24.02),Observation.UP,at(23.6));
        check("UP settled before deadline still qualifies on next loop",w.getResult()==Result.VISION_UP_SETTLED);
        w.startDeadlineCheck(at(24.1),T,24,.3);w.update(at(24.1),Observation.UP,at(24));
        check("UP first seen after deadline cannot authorize CLOSE",w.getResult()==Result.TIMED_OUT);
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
            check("third-tip help accepts current NEAR UP",f.vision.getNearHelpObservation()==HiveVisionSubsystem2026.FarHelpObservation.UP);
            set(f.vision,"currentFace",Face.FAR);
            check("NEAR rescue never reuses FAR evidence",f.vision.getNearHelpObservation()==HiveVisionSubsystem2026.FarHelpObservation.UNAVAILABLE);
            check("help accepts confirmed FAR UP",f.vision.getFarHelpObservation()==HiveVisionSubsystem2026.FarHelpObservation.UP);
            long helpNow=System.nanoTime();
            f.tracker.update(helpNow,true,0,4,false,false);
            set(f.vision,"lastAcceptedFrameNanos",helpNow);
            check("healthy UNKNOWN/no tags cannot bypass help protection",f.vision.getFarHelpObservation()==HiveVisionSubsystem2026.FarHelpObservation.NOT_UP);
            set(f.vision,"lastAcceptedFrameNanos",helpNow-1_000_000_000L);
            check("stale help data uses unavailable fallback",f.vision.getFarHelpObservation()==HiveVisionSubsystem2026.FarHelpObservation.UNAVAILABLE);
            f=new Fixture();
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

    private static void automaticPartnerHelp() throws Exception {
        GlobalRobotData.COLOR original=GlobalRobotData.allianceSide;
        try {
            GlobalRobotData.allianceSide=GlobalRobotData.COLOR.RED;
            CloseWithPartnerWithTurret a=new CloseWithPartnerWithTurret();
            double deadline=CloseWithPartnerWithTurret.PARTNER_HELP_DEADLINE_SECONDS;
            var transit=a.closeToFarShooting();var park=a.parkingFromFar();
            close("automatic transit begins at CLOSE X",transit.getPoint(0).getX(),a.closeShoot2().getPoint(1).getX());
            close("automatic transit begins at CLOSE Y",transit.getPoint(0).getY(),a.closeShoot2().getPoint(1).getY());
            close("automatic transit ends at FAR X",transit.getPoint(1).getX(),35);
            close("automatic transit ends at FAR Y",transit.getPoint(1).getY(),120);
            close("automatic FAR chassis heading",transit.getHeadingGoal(1),Math.toRadians(117));
            close("automatic transit to parking joins X",transit.getPoint(1).getX(),park.getPoint(0).getX());
            close("automatic transit to parking joins Y",transit.getPoint(1).getY(),park.getPoint(0).getY());
            for(int i=0;i<=100;i++)check("automatic help uses left hive corridor",transit.getPoint(i/100.).getX()<=43);
            for(Field field:a.getClass().getDeclaredFields())if(field.getType()==com.pedropathing.paths.PathChain.class) {
                field.setAccessible(true);field.set(a,new com.pedropathing.paths.PathChain(new com.pedropathing.paths.Path(
                        new com.pedropathing.geometry.BezierLine(new com.pedropathing.geometry.Pose(0,0),new com.pedropathing.geometry.Pose(1,1)))));
            }
            Method factory=a.getClass().getDeclaredMethod("automaticPartnerSequence");factory.setAccessible(true);
            dev.nextftc.core.commands.groups.CommandGroup seq=(dev.nextftc.core.commands.groups.CommandGroup)factory.invoke(a);
            check("automatic plan prepares CLOSE before waiting",hasPath(seq.getCommands()[0],get(a,"closeshoot2Path")));
            Object branch=seq.getCommands()[3];
            Command help=(Command)get(branch,"falseCommand"),ready=(Command)get(branch,"trueCommand");
            check("timeout branch goes from CLOSE to FAR",hasPath(help,get(a,"closeToFarPath")));
            check("timeout branch uses FAR parking",hasPath(help,get(a,"parkingFromFarPath")));
            check("timeout branch skips flower pickup",!hasPath(help,get(a,"flowerNearFromClosePath")));
            check("UP branch retains near flower",hasPath(ready,get(a,"flowerNearFromClosePath")));
            Method helper=a.getClass().getDeclaredMethod("waitForPartnerUpOrHelpDeadline");helper.setAccessible(true);
            Method decision=a.getClass().getDeclaredMethod("partnerConfirmedUp");decision.setAccessible(true);
            Fixture f=new Fixture(true);set(f.vision,"lastAcceptedFrameNanos",System.nanoTime()-1_000_000_000L);
            set(a,"startPressedNanos",System.nanoTime()-(long)((deadline-4)*1e9));set(a,"firstVolleyDoneNanos",System.nanoTime()-2_000_000_000L);
            Command c=(Command)helper.invoke(a);c.start();
            HiveUpWait2026 wait=(HiveUpWait2026)get(a,"partnerHiveWait");
            check("production helper clocks from Play rather than preload completion",wait.isWaiting()&&wait.getReferenceElapsedSeconds()>=deadline-4&&wait.getReferenceElapsedSeconds()<deadline-3.5);
            c.stop(true);
            set(a,"startPressedNanos",System.nanoTime()-(long)((deadline+.1)*1e9));c=(Command)helper.invoke(a);c.start();
            check("stale camera at configured deadline selects help",c.isDone()&&wait.getResult()==Result.TIMED_OUT&&!(boolean)decision.invoke(a));c.stop(false);
            f=new Fixture(true);set(a,"startPressedNanos",System.nanoTime()-(long)((deadline-4)*1e9));c=(Command)helper.invoke(a);c.start();
            check("fresh settled UP before configured deadline selects CLOSE",c.isDone()&&(boolean)decision.invoke(a));c.stop(false);
            f=new Fixture(true);set(f.vision,"confirmedUpSinceNanos",System.nanoTime()-20_000_000L);
            set(a,"startPressedNanos",System.nanoTime()-(long)((deadline+.01)*1e9));c=(Command)helper.invoke(a);c.start();
            check("production helper permits pending same-streak UP grace",!c.isDone()&&wait.describe().contains("up_grace=true"));
            f.tracker.update(System.nanoTime(),true,0,4,false,false);c.update();
            check("production helper loses grace immediately on tag loss",c.isDone()&&wait.getResult()==Result.TIMED_OUT);c.stop(false);
            f=new Fixture(true);set(f.vision,"confirmedUpSinceNanos",System.nanoTime()-1_000_000L);
            set(a,"startPressedNanos",System.nanoTime()-(long)((deadline+.01)*1e9));c=(Command)helper.invoke(a);c.start();
            check("production helper rejects first confirmation after deadline",c.isDone()&&wait.getResult()==Result.TIMED_OUT);c.stop(false);
        } finally {GlobalRobotData.allianceSide=original;}
    }
    private static void farCloseFlowerRouting() throws Exception {
        GlobalRobotData.COLOR original=GlobalRobotData.allianceSide;
        boolean pulses=org.firstinspires.ftc.teamcode.subsystems.LEDControlSubsystem2026.STAGE_PULSES_ENABLED;
        double timeout=FarWithPartnerWithTurret.CLOSE_HIVE_MAX_WAIT_SECONDS;
        try {
            GlobalRobotData.allianceSide=GlobalRobotData.COLOR.RED;
            org.firstinspires.ftc.teamcode.subsystems.LEDControlSubsystem2026.STAGE_PULSES_ENABLED=false;
            for(String kind:new String[]{"UP","DOWN","UNKNOWN","STALE","WRONG_FACE","WRONG_ALLIANCE","PENDING"}) {
                Fixture f=new Fixture(true);long now=System.nanoTime();
                if(kind.equals("DOWN")||kind.equals("UNKNOWN")||kind.equals("PENDING")) {
                    f.tracker.resetDetection();
                    f.tracker.update(now-400_000_000L,true,0,4,false,true);
                    f.tracker.update(now,true,0,5,false,true);
                    set(f.vision,"state",kind.equals("DOWN")?HiveState.DOWN:HiveState.UNKNOWN);
                    set(f.vision,"clearHiveView",kind.equals("DOWN"));
                }
                if(kind.equals("STALE"))set(f.vision,"lastAcceptedFrameNanos",now-1_000_000_000L);
                if(kind.equals("WRONG_FACE"))set(f.vision,"currentFace",Face.FAR);
                if(kind.equals("WRONG_ALLIANCE"))set(f.vision,"trackedAlliance",GlobalRobotData.COLOR.BLUE);
                FarWithPartnerWithTurret.CLOSE_HIVE_MAX_WAIT_SECONDS=kind.equals("PENDING")?.5:0;
                FarWithPartnerWithTurret a=new FarWithPartnerWithTurret();
                Method helper=a.getClass().getDeclaredMethod("waitForCloseHiveUpOrTimeout");helper.setAccessible(true);
                Method decision=a.getClass().getDeclaredMethod("closeHiveReady");decision.setAccessible(true);
                Command c=(Command)helper.invoke(a);c.start();
                HiveUpWait2026 wait=(HiveUpWait2026)get(a,"closeHiveWait");
                check("actual Far Close adapter opts into bounded UP grace",wait.describe().contains("up_grace=true"));
                if(kind.equals("PENDING")) {
                    check("Far auto local check waits only its configured interval",!c.isDone());
                    c.stop(true);c.update();
                    check("parking interruption cancels the local check",c.isDone()&&wait.getResult()==Result.CANCELLED);
                } else {
                    check("Far auto local check completes "+kind,c.isDone());
                    check("Far auto selects CLOSE only for fresh NEAR UP "+kind,(boolean)decision.invoke(a)==kind.equals("UP"));
                    c.stop(false);
                }
            }
        } finally {
            GlobalRobotData.allianceSide=original;
            org.firstinspires.ftc.teamcode.subsystems.LEDControlSubsystem2026.STAGE_PULSES_ENABLED=pulses;
            FarWithPartnerWithTurret.CLOSE_HIVE_MAX_WAIT_SECONDS=timeout;
        }
    }
    private static void farOpeningAdapters() throws Exception {
        GlobalRobotData.COLOR original=GlobalRobotData.allianceSide;
        try {
            GlobalRobotData.allianceSide=GlobalRobotData.COLOR.RED;
            for(Object auto:new Object[]{new FarWithPartnerWithTurret(),
                    new org.firstinspires.ftc.teamcode.pedroPathing.CloseWithPartnerShootingOnlyOnceWithTurret()}) {
                boolean far=auto instanceof FarWithPartnerWithTurret;
                Field enabled=auto.getClass().getField(far?"USE_HIVE_VISION_WAIT":"FAR_PARTNER_USE_HIVE_VISION_WAIT");
                boolean saved=enabled.getBoolean(null);
                try {
                    enabled.setBoolean(null,true);
                    double timeout=far?10:auto.getClass().getField("FAR_PARTNER_FIRST_SHOT_DELAY_SECONDS").getDouble(null);
                    if(far)set(auto,"firstShotDelaySeconds",timeout);
                    Fixture f=new Fixture(true);set(f.vision,"currentFace",Face.FAR);
                    set(f.vision,"confirmedUpSinceNanos",System.nanoTime()-20_000_000L);
                    set(auto,"startPressedNanos",System.nanoTime()-(long)((timeout+.01)*1e9));
                    Method m=auto.getClass().getDeclaredMethod(far?"waitForHiveUpOrPartnerTimeout":"waitForFarHiveUpOrTimeout");m.setAccessible(true);
                    Command c=(Command)m.invoke(auto);c.start();
                    HiveUpWait2026 wait=(HiveUpWait2026)get(auto,far?"farHiveWait":"farPartnerHiveWait");
                    check("Far opening adapter enables same-streak grace "+auto.getClass().getSimpleName(),!c.isDone()&&wait.describe().contains("up_grace=true"));
                    set(f.vision,"currentFace",Face.NEAR);c.update();
                    check("Far opening grace rejects lost/wrong-face confirmation",c.isDone()&&wait.getResult()==Result.TIMED_OUT);c.stop(false);
                } finally {enabled.setBoolean(null,saved);}
            }
        } finally {GlobalRobotData.allianceSide=original;}
    }

    private static Object get(Object target,String name)throws Exception {
        Field f=target.getClass().getDeclaredField(name);f.setAccessible(true);return f.get(target);
    }
    private static boolean hasPath(Command c,Object path)throws Exception {
        if(c instanceof dev.nextftc.extensions.pedro.FollowPath)return get(c,"path")==path;
        if(c instanceof dev.nextftc.core.commands.groups.CommandGroup) {
            for(Command child:((dev.nextftc.core.commands.groups.CommandGroup)c).getCommands())if(hasPath(child,path))return true;
        } else for(Field f:c.getClass().getDeclaredFields())if(Command.class.isAssignableFrom(f.getType())) {
            f.setAccessible(true);Command child=(Command)f.get(c);if(child!=null&&hasPath(child,path))return true;
        }
        return false;
    }

    private static final class Fixture {
        final HiveVisionSubsystem2026 vision;
        final HiveVisionTracker2026 tracker=new HiveVisionTracker2026(0,2,250,.25);
        Fixture() throws Exception { this(false); }
        Fixture(boolean singleton) throws Exception {
            Constructor<HiveVisionSubsystem2026> constructor=HiveVisionSubsystem2026.class.getDeclaredConstructor();constructor.setAccessible(true);
            vision=singleton?HiveVisionSubsystem2026.INSTANCE:constructor.newInstance();long now=System.nanoTime();
            tracker.update(now-60_000_000L,true,0,1,true,false);
            tracker.update(now-30_000_000L,true,0,2,true,false);
            tracker.update(now,true,0,3,true,false);
            set(vision,"tracker",tracker);set(vision,"trackedAlliance",GlobalRobotData.COLOR.RED);
            set(vision,"currentFace",Face.NEAR);set(vision,"state",HiveState.UP);
            set(vision,"lastAcceptedFrameNanos",now);set(vision,"confirmedUpSinceNanos",now-500_000_000L);
            @SuppressWarnings("unchecked") java.util.Map<GlobalRobotData.COLOR,org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026> history=
                    (java.util.Map<GlobalRobotData.COLOR,org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026>)get(vision,"faceHistory");
            for(GlobalRobotData.COLOR color:GlobalRobotData.COLOR.values())history.put(color,new org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026());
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

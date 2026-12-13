import java.lang.reflect.*;
import java.util.*;
import java.util.function.*;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.*;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.*;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.groups.*;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.extensions.pedro.*;
import kotlin.jvm.functions.Function0;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.util.*;
import org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026.Face;
import org.firstinspires.ftc.teamcode.GlobalRobotData;

/** Production routes, per-shot RPMs, camera clocks, start selection, heading turns and cancellation. */
public final class FastTipping2026Test {
    static int checks;
    static boolean randomBalls;
    static FastTippingWithPartnerTryFor4 auto;
    static ShotSequenceController2026 shots;
    static AutonomousShotCoordinator2026 coordinator;
    static TestFollower follower;
    static final List<String> visited=new ArrayList<>();
    static final List<Double> fired=new ArrayList<>();
    static List<String> expected;
    static final String[] RPM={"CLOSE_SHOT_1_PRELOAD_RPM","CLOSE_SHOT_2_FAR_RPM","CLOSE_SHOT_3_CLOSE_RPM",
            "CLOSE_SHOT_3_FAR_FALLBACK_RPM","CLOSE_SHOT_4_RANDOM_FAR_RPM","FAR_SHOT_1_PRELOAD_RPM","FAR_SHOT_2_CLOSE_RPM","FAR_SHOT_3_RANDOM_FAR_RPM","CLOSE_SHOT_4_RESCUE_CLOSE_RPM"};

    public static void main(String[] args)throws Exception {
        geometry();
        Field ff=PedroComponent.class.getDeclaredField("_follower");ff.setAccessible(true);Object oldFollower=ff.get(null);
        Map<String,Object> original=new LinkedHashMap<>();
        boolean pulses=LEDControlSubsystem2026.STAGE_PULSES_ENABLED;
        boolean thirdTipRescue=FastTippingWithPartnerTryFor4.ENABLE_THIRD_TIP_RESCUE;
        try {
            Class<?> u=Class.forName("sun.misc.Unsafe");Field uf=u.getDeclaredField("theUnsafe");uf.setAccessible(true);
            follower=(TestFollower)u.getMethod("allocateInstance",Class.class).invoke(uf.get(null),TestFollower.class);ff.set(null,follower);
            original.put("flower",get(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake"));set(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake",fake(Servo.class));
            original.put("turret",get(TurretSubsystem2026.INSTANCE,"controller"));
            set(TurretSubsystem2026.INSTANCE,"controller",new TurretController2026(TurretController2026.Mode.CHASSIS_ONLY,new TurretController2026.Config(),null,0));
            for(String motor:new String[]{"intakeMotor","transferMotor","feederMotor"}){
                original.put(motor,get(IntakeWithSensorsSubsystem2026.INSTANCE,motor));set(IntakeWithSensorsSubsystem2026.INSTANCE,motor,fake(DcMotorEx.class));}
            LEDControlSubsystem2026.STAGE_PULSES_ENABLED=false;
            for(String field:RPM){original.put(field,FastTippingWithPartnerTryFor4.class.getField(field).getDouble(null));
                FastTippingWithPartnerTryFor4.class.getField(field).setDouble(null,2600+101*Arrays.asList(RPM).indexOf(field));}
            controls();partnerRescueWait();
            for(boolean far:new boolean[]{false,true})for(boolean up:new boolean[]{false,true})routes(far,true,up);
            for(boolean far:new boolean[]{false,true})routes(far,true,true,false);
            routes(true,false,false);routes(false,true,false,true,false);routes(false,true,true,true,false);
            check("third-tip rescue defaults off",!FastTippingWithPartnerTryFor4.ENABLE_THIRD_TIP_RESCUE);
            randomBalls=true;routes(false,true,true,false,false);
            FastTippingWithPartnerTryFor4.ENABLE_THIRD_TIP_RESCUE=true;
            routes(false,true,true,false,false);
            randomBalls=false;routes(false,true,true,false,false);cameraChecks();turnAndReanchor();deadline();
        } finally {
            if(coordinator!=null)coordinator.cancel();
            for(String field:RPM)if(original.containsKey(field))FastTippingWithPartnerTryFor4.class.getField(field).set(null,original.get(field));
            ff.set(null,oldFollower);set(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake",original.get("flower"));
            set(TurretSubsystem2026.INSTANCE,"controller",original.get("turret"));
            for(String motor:new String[]{"intakeMotor","transferMotor","feederMotor"})set(IntakeWithSensorsSubsystem2026.INSTANCE,motor,original.get(motor));
            LEDControlSubsystem2026.STAGE_PULSES_ENABLED=pulses;
            FastTippingWithPartnerTryFor4.ENABLE_THIRD_TIP_RESCUE=thirdTipRescue;
        }
        System.out.println("Passed "+checks+" fast-tipping production checks.");
    }
    static void geometry()throws Exception {
        var a=new FastTippingWithPartnerTryFor4();
        Path[] close={a.gardenintakeFromClose(),a.gardenToFarShooting(),a.flowerNearFromFar(),a.closeShootingFromFlower(),
                a.randomPickupBallPath(),a.randomPickupToFarShooting(),a.parkingFromFar()};
        Path[] far={a.farRoleFlower(),a.farRoleThroughHiveToShoot(),a.farRoleRandomPickupFromClose(),a.farRoleShootingFromRandomPickup(),a.farRoleParking()};
        for(Path[] route:new Path[][]{close,far})for(int i=0;i<route.length;i++){
            if(i>0){same("path position joins",route[i-1].getPoint(1),route[i].getPoint(0));
                if(route!=close||i!=4&&i!=5)angle("heading joins",route[i-1].getHeadingGoal(1),route[i].getHeadingGoal(0));}
            for(int k=0;k<=100;k++){Pose p=route[i].getPoint(k/100.);check("finite field path",Double.isFinite(p.getX())&&Double.isFinite(p.getY())&&p.getX()>=0&&p.getX()<=144&&p.getY()>=0&&p.getY()<=144);check("finite heading",Double.isFinite(route[i].getHeadingGoal(k/100.)));}
        }
        same("timeout joins final park",a.farRoleTimeoutThroughHive().endPose(),a.farRoleParking().getPose(0));
        same("help return starts at Close",a.closeToFarShooting().getPose(0),a.closeShootingFromFlower().endPose());
        same("help goes to normal Far",a.closeToFarShooting().endPose(),a.gardenToFarShooting().endPose());
        for(Pose p:new Pose[]{a.gardenintakeFromClose().getPose(0),a.gardenToFarShooting().endPose(),a.closeShootingFromFlower().endPose(),
                a.farRoleFlower().getPose(0),a.farRoleThroughHiveToShoot().endPose(),a.farRoleShootingFromRandomPickup().endPose()}){
            Method m=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);m.setAccessible(true);Object shot=m.invoke(null,p);
            double angle=Math.atan2((double)get(shot,"aimY")-p.getY(),(double)get(shot,"aimX")-p.getX())-p.getHeading()-Math.PI;
            check("shooting goal is within +/-90 turret travel",Math.abs(Math.toDegrees(Math.atan2(Math.sin(angle),Math.cos(angle))))<=90);
        }
        near("new CLOSE regression estimate",a.FAR_SHOT_2_CLOSE_RPM,Math.round(Pickles2026Teleop.regressionFlywheelRpm(61.1702,14.5853)));
        near("new FAR regression estimate",a.FAR_SHOT_3_RANDOM_FAR_RPM,Math.round(Pickles2026Teleop.regressionFlywheelRpm(56.9808,125.4761)));
        near("Close UP cutoff is after Play",a.FAR_CLOSE_UP_DEADLINE_SECONDS,22);
    }
    static void controls()throws Exception {
        auto=new FastTippingWithPartnerTryFor4();follower.pose=auto.gardenintakeFromClose().getPose(0);
        check("default Close role",!(boolean)get(auto,"startOnFarSide"));
        Method m=auto.getClass().getDeclaredMethod("updateRoleSelection",boolean.class,boolean.class);m.setAccessible(true);
        int writes=follower.writes;m.invoke(auto,true,false);same("Up sets Far starting pose",follower.pose,auto.farRoleFlower().getPose(0));
        m.invoke(auto,true,false);check("held Up does not reset repeatedly",follower.writes==writes+1);
        m.invoke(auto,false,true);same("Down resets Close starting pose",follower.pose,auto.gardenintakeFromClose().getPose(0));
    }
    static void partnerRescueWait()throws Exception {
        AloneTurretLastShot2026Test.fixture("DOWN");
        auto=new FastTippingWithPartnerTryFor4();
        check("partner rescue is default",!(boolean)get(auto,"rescueSecondTip"));
        Method choose=auto.getClass().getDeclaredMethod("updateRescueSelection",boolean.class,boolean.class);choose.setAccessible(true);
        choose.invoke(auto,true,false);check("Left enables our rescue",(boolean)get(auto,"rescueSecondTip"));
        choose.invoke(auto,false,true);check("Right selects partner rescue",!(boolean)get(auto,"rescueSecondTip"));
        set(auto,"startPressedNanos",System.nanoTime()-10_000_000_000L);
        Command wait=(Command)invoke(auto,"waitForCloseUpSnapshot");wait.start();wait.update();
        check("partner rescue waits beyond the four-second arrival check",((HiveUpWait2026)get(auto,"closeHiveWait")).isWaiting());
        check("partner rescue uses Play parking deadline",((HiveUpWait2026)get(auto,"closeHiveWait")).describe().contains("timeout_s=27.0"));
        wait.stop(true);
        check("parking interruption cancels partner wait",((HiveUpWait2026)get(auto,"closeHiveWait")).getResult()==HiveUpWait2026.Result.CANCELLED);
        auto=new FastTippingWithPartnerTryFor4();set(auto,"startPressedNanos",System.nanoTime()-28_000_000_000L);
        wait=(Command)invoke(auto,"waitForCloseUpSnapshot");wait.start();
        check("late partner rescue arrival times out for park",wait.isDone()&&!(boolean)invoke(auto,"closeHiveReady"));
        wait.stop(false);
    }
    static void routes(boolean far,boolean openingUp,boolean closeUp)throws Exception {
        routes(far,openingUp,closeUp,true);
    }
    static void routes(boolean far,boolean openingUp,boolean closeUp,boolean randomUp)throws Exception {
        routes(far,openingUp,closeUp,randomUp,true);
    }
    static void routes(boolean far,boolean openingUp,boolean closeUp,boolean randomUp,boolean rescue)throws Exception {
        auto=new FastTippingWithPartnerTryFor4();invoke(auto,"buildPaths");set(auto,"startOnFarSide",far);
        set(auto,"rescueSecondTip",rescue);
        follower.pose=far?auto.farRoleFlower().getPose(0):auto.gardenintakeFromClose().getPose(0);
        set(get(auto,"openingHiveWait"),"result",openingUp?HiveUpWait2026.Result.VISION_UP_SETTLED:HiveUpWait2026.Result.TIMED_OUT);
        set(get(auto,"closeHiveWait"),"result",closeUp?HiveUpWait2026.Result.VISION_UP_SETTLED:HiveUpWait2026.Result.TIMED_OUT);
        set(get(auto,"randomHiveWait"),"result",randomUp?HiveUpWait2026.Result.VISION_UP_SETTLED:HiveUpWait2026.Result.TIMED_OUT);
        shots=(ShotSequenceController2026)get(auto,"shotSequence");coordinator=(AutonomousShotCoordinator2026)get(auto,"autonomousShots");
        List<String> targets;
        if(!far){expected=new ArrayList<>(List.of("gardenPath","gardenBackupPath","gardenReturnPath","gardenToFarPath","nearFlowerPath","closeReturnPath"));
            expected.addAll(closeUp?List.of("closeRandomPickupPath","closeRandomShotPath","closeParkingPath"):List.of("closeFallbackPath","closeParkingPath"));
            if(closeUp&&!randomUp&&!rescue&&FastTippingWithPartnerTryFor4.ENABLE_THIRD_TIP_RESCUE&&randomBalls){
                expected=new ArrayList<>(expected.subList(0,expected.size()-1));
                expected.addAll(List.of("randomFarToCloseRescuePath","closeWaitParkingPath"));
            }
            if(!closeUp&&!rescue){expected=new ArrayList<>(expected.subList(0,expected.size()-2));expected.add("closeWaitParkingPath");}
            targets=closeUp?(randomUp?List.of(RPM[0],RPM[1],RPM[2],RPM[4]):(!rescue&&FastTippingWithPartnerTryFor4.ENABLE_THIRD_TIP_RESCUE&&randomBalls?List.of(RPM[0],RPM[1],RPM[2],RPM[8]):List.of(RPM[0],RPM[1],RPM[2]))):rescue?List.of(RPM[0],RPM[1],RPM[3]):List.of(RPM[0],RPM[1]);
        }else if(!openingUp){expected=List.of("farOpeningParkPath");targets=List.of();}
        else if(!closeUp){expected=List.of("farFlowerPath","farCloseShotPath","farTimeoutPath","farParkingPath");targets=List.of(RPM[5]);}
        else {expected=List.of("farFlowerPath","farCloseShotPath","farRandomPickupPath","farRandomShotPath","farParkingPath");targets=randomUp?List.of(RPM[5],RPM[6],RPM[7]):List.of(RPM[5],RPM[6]);}
        IntakeWithSensorsSubsystem2026.INSTANCE.setBallCount(0);visited.clear();fired.clear();
        walk((Command)invoke(auto,"autonomousSequence"));
        check("actual route "+far+"/"+openingUp+"/"+closeUp+": "+visited,visited.equals(expected));
        check("actual volley count",fired.size()==targets.size());
        for(int i=0;i<targets.size();i++)near("per-shot RPM "+targets.get(i),fired.get(i),auto.getClass().getField(targets.get(i)).getDouble(null));
        coordinator.cancel();
    }
    static void walk(Command c)throws Exception {
        if(c instanceof FollowPath){Object chain=get(c,"path");String name=null;for(Field f:auto.getClass().getDeclaredFields())if(f.getType()==PathChain.class){f.setAccessible(true);if(f.get(auto)==chain)name=f.getName();}
            check("expected nominal path",name!=null&&name.equals(expected.get(visited.size())));visited.add(name);follower.pose=((PathChain)chain).endPose();}
        else if(c instanceof IfElseCommand){
            if(!visited.isEmpty()&&visited.get(visited.size()-1).equals("closeRandomShotPath"))
                IntakeWithSensorsSubsystem2026.INSTANCE.setBallCount(randomBalls?1:0);
            @SuppressWarnings("unchecked") Function0<Boolean> f=(Function0<Boolean>)get(c,"condition");walk((Command)get(c,f.invoke()?"trueCommand":"falseCommand"));}
        else if(c instanceof CommandGroup){for(Command child:((CommandGroup)c).getCommands())walk(child);}
        else if(c instanceof InstantCommand || c instanceof AutonomousShotCoordinator2026.ShotCommand){
            int before=shots.getSequenceCount();c.start();if(c instanceof AutonomousShotCoordinator2026.ShotCommand&&shots.getSequenceCount()==before){set(c,"ready",(BooleanSupplier)()->true);c.update();}
            if(shots.getSequenceCount()>before){fired.add(ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm());set(shots,"active",false);set(shots,"endReason","FEED_TIMER_COMPLETE");coordinator.update();shots.cancel();}
        }else{
            if(c.name().startsWith("Hive UP wait:")){
                if(c.name().contains("FAST_RANDOM_FAR"))check("final UP wait follows the random shooting approach",
                        visited.get(visited.size()-1).equals((boolean)get(auto,"startOnFarSide")?"farRandomShotPath":"closeRandomShotPath"));
                return;
            }
            if(c.name().equals("Fast CLOSE hive check"))return;
            for(Field f:c.getClass().getDeclaredFields()){f.setAccessible(true);
                if(Supplier.class.isAssignableFrom(f.getType()) && f.getName().contains("actualPath")){PathChain actual=(PathChain)((Supplier<?>)f.get(c)).get();String next=expected.get(visited.size());
                    same("dynamic route keeps endpoint",actual.endPose(),((PathChain)get(auto,next)).endPose());
                    same("dynamic route starts at actual pose",actual.firstPath().getPose(0),follower.pose);visited.add(next);follower.pose=actual.endPose();return;}
                if(Command.class.isAssignableFrom(f.getType())){Command child=(Command)f.get(c);if(child!=null)walk(child);}
            }
        }
    }
    static void cameraChecks()throws Exception {
        GlobalRobotData.allianceSide=GlobalRobotData.COLOR.RED;
        double timeout=auto.CLOSE_HIVE_CHECK_SECONDS,settle=auto.HIVE_UP_SETTLE_SECONDS;
        try{
            FastTippingWithPartnerTryFor4.CLOSE_HIVE_CHECK_SECONDS=0;FastTippingWithPartnerTryFor4.HIVE_UP_SETTLE_SECONDS=0;
            for(String kind:new String[]{"UP","DOWN","STALE","WRONG_FACE","MISSING"}){
                AloneTurretLastShot2026Test.fixture(kind);auto=new FastTippingWithPartnerTryFor4();set(auto,"rescueSecondTip",true);Command c=(Command)invoke(auto,"waitForCloseUpSnapshot");c.start();c.update();
                check("Close check only accepts fresh positive UP "+kind,(boolean)invoke(auto,"closeHiveReady")==kind.equals("UP"));c.stop(false);
            }
            AloneTurretLastShot2026Test.fixture("DOWN");auto=new FastTippingWithPartnerTryFor4();set(auto,"startPressedNanos",System.nanoTime()-22_100_000_000L);
            Command wait=(Command)invoke(auto,"waitForFarRoleCloseUp");wait.start();for(int i=0;i<12&&!wait.isDone();i++)wait.update();
            check("22 seconds since Play releases a newly reached wait",((HiveUpWait2026)get(auto,"closeHiveWait")).getResult()==HiveUpWait2026.Result.TIMED_OUT);wait.stop(false);
            AloneTurretLastShot2026Test.fixture("UP");set(HiveVisionSubsystem2026.INSTANCE,"currentFace",Face.FAR);
            auto=new FastTippingWithPartnerTryFor4();set(auto,"startPressedNanos",System.nanoTime()-2_000_000_000L);
            wait=(Command)invoke(auto,"waitForFarOpeningUp");wait.start();for(int i=0;i<12&&!wait.isDone();i++)wait.update();
            check("opening requires current Far UP",(boolean)invoke(auto,"openingHiveReady"));wait.stop(false);
            randomCameraChecks();
        }finally{FastTippingWithPartnerTryFor4.CLOSE_HIVE_CHECK_SECONDS=timeout;FastTippingWithPartnerTryFor4.HIVE_UP_SETTLE_SECONDS=settle;}
    }
    static void randomCameraChecks()throws Exception {
        for(boolean far:new boolean[]{false,true})for(String kind:new String[]{"UP","DOWN","STALE","WRONG_FACE","MISSING"}){
            AloneTurretLastShot2026Test.fixture(kind);
            // The shared fixture models a NEAR check; invert its face for this FAR check.
            set(HiveVisionSubsystem2026.INSTANCE,"currentFace",kind.equals("WRONG_FACE")?Face.NEAR:Face.FAR);
            auto=new FastTippingWithPartnerTryFor4();set(auto,"startOnFarSide",far);
            set(auto,"startPressedNanos",System.nanoTime()-10_000_000_000L);
            shots=(ShotSequenceController2026)get(auto,"shotSequence");coordinator=(AutonomousShotCoordinator2026)get(auto,"autonomousShots");
            Command c=(Command)invoke(auto,"shootRandomPickupWhenFarUp");
            // Isolate camera permission from the independently tested turret readiness gate.
            Command branch=(Command)get(((CommandGroup)c).getCommands()[2],"trueCommand");
            set(((CommandGroup)branch).getCommands()[1],"ready",(BooleanSupplier)()->true);
            c.start();
            for(int i=0;i<15&&!c.isDone();i++)c.update();
            HiveUpWait2026 policy=(HiveUpWait2026)get(auto,"randomHiveWait");
            if(kind.equals("UP")){
                check("random shot accepts fresh Far UP for either start",policy.getResult()==HiveUpWait2026.Result.VISION_UP_SETTLED);
                check("confirmed random shot begins feeding",shots.getSequenceCount()==1);
            }else{
                check("random shot keeps waiting for positive Far UP: "+kind,policy.isWaiting());
                check("unconfirmed random shot never feeds: "+kind,shots.getSequenceCount()==0);
            }
            c.stop(true);coordinator.cancel();
            if(!kind.equals("UP"))check("interrupted final wait is cancelled",policy.getResult()==HiveUpWait2026.Result.CANCELLED);
        }
        AloneTurretLastShot2026Test.fixture("DOWN");set(HiveVisionSubsystem2026.INSTANCE,"currentFace",Face.FAR);
        auto=new FastTippingWithPartnerTryFor4();set(auto,"startPressedNanos",System.nanoTime()-28_000_000_000L);
        shots=(ShotSequenceController2026)get(auto,"shotSequence");coordinator=(AutonomousShotCoordinator2026)get(auto,"autonomousShots");
        Command c=(Command)invoke(auto,"shootRandomPickupWhenFarUp");c.start();for(int i=0;i<15&&!c.isDone();i++)c.update();
        check("final wait ends at parking cutoff",((HiveUpWait2026)get(auto,"randomHiveWait")).getResult()==HiveUpWait2026.Result.TIMED_OUT);
        check("timeout skips feeding",c.isDone()&&shots.getSequenceCount()==0);c.stop(false);
    }
    static void turnAndReanchor()throws Exception {
        auto=new FastTippingWithPartnerTryFor4();follower.pose=auto.closeShootingFromFlower().endPose();
        Method m=auto.getClass().getDeclaredMethod("turnToHeading",DoubleSupplier.class);m.setAccessible(true);
        Command turn=(Command)m.invoke(auto,(DoubleSupplier)()->auto.randomPickupBallPath().getHeadingGoal(0));turn.start();
        same("preturn holds translation",follower.held,follower.pose);
        angle("preturn faces travel tangent",follower.held.getHeading(),auto.randomPickupBallPath().getHeadingGoal(0));
        check("preturn waits while misaligned",!turn.isDone());follower.pose=follower.held;check("preturn releases aligned",turn.isDone());
        turn.stop(true);check("cancelled preturn releases follower",follower.breaks>0);
    }
    static void deadline()throws Exception {
        Class<?> cls=Class.forName(FastTippingWithPartnerTryFor4.class.getName()+"$ParkDeadlineCommand");
        Constructor<?> ct=cls.getDeclaredConstructor(Command.class,Supplier.class,BooleanSupplier.class,Runnable.class);ct.setAccessible(true);
        List<String> events=new ArrayList<>();boolean[] due={false};
        Command routine=new Command(){@Override public void start(){events.add("routine");}@Override public boolean isDone(){return false;}@Override public void stop(boolean x){events.add("cancel");}};
        Command park=new Command(){@Override public void start(){events.add("park");}@Override public boolean isDone(){return false;}};
        Command wrapper=(Command)ct.newInstance(routine,(Supplier<Command>)()->park,(BooleanSupplier)()->due[0],(Runnable)()->events.add("outputs off"));
        wrapper.start();due[0]=true;wrapper.update();check("deadline cancels then clears outputs then parks",events.equals(List.of("routine","cancel","outputs off","park")));
        wrapper.update();check("deadline cannot restart parking",events.size()==4);wrapper.stop(true);
    }
    public static final class TestFollower extends Follower {
        Pose pose,held;int writes,breaks;
        private TestFollower(){super(null,null,null);}
        @Override public Pose getPose(){return pose;}
        @Override public void setStartingPose(Pose p){pose=p.copy();writes++;}
        @Override public PathBuilder pathBuilder(){return new PathBuilder(this,Constants.pathConstraints);}
        @Override public void holdPoint(Pose p){held=p.copy();}
        @Override public void breakFollowing(){breaks++;}
    }
    static Object fake(Class<?> type){return Proxy.newProxyInstance(type.getClassLoader(),new Class<?>[]{type},(p,m,a)->{
        if(m.getReturnType()==double.class)return .5;if(m.getReturnType()==int.class)return 0;if(m.getReturnType()==boolean.class)return false;return null;});}
    static Object invoke(Object o,String n)throws Exception{Method m=o.getClass().getDeclaredMethod(n);m.setAccessible(true);return m.invoke(o);}
    static Object get(Object o,String n)throws Exception{Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);return f.get(o);}
    static void set(Object o,String n,Object v)throws Exception{Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);f.set(o,v);}
    static void check(String n,boolean b){checks++;if(!b)throw new AssertionError(n);}
    static void near(String n,double a,double b){check(n,Math.abs(a-b)<1e-5);}
    static void same(String n,Pose a,Pose b){check(n,a.distanceFrom(b)<1e-5);}
    static void angle(String n,double a,double b){near(n,Math.atan2(Math.sin(a-b),Math.cos(a-b)),0);}
}

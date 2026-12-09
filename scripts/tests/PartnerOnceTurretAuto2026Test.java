import java.lang.reflect.*;
import java.util.*;
import java.util.function.BooleanSupplier;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.*;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.Servo;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.groups.CommandGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.extensions.pedro.*;
import kotlin.jvm.functions.Function0;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.util.*;

/** Production path geometry, camera adapter and branch/RPM sequencing; no robot hardware. */
public final class PartnerOnceTurretAuto2026Test {
    private static int checks;
    private static final String[] RPM_FIELDS={"SHOT_1_PRELOAD_RPM","SHOT_2_FAR_RPM","SHOT_3_CLOSE_RPM","SHOT_3_FAR_FALLBACK_RPM","SHOT_4_CLOSE_RPM"};
    private static final Map<String,Path> GEOMETRY = new LinkedHashMap<>();
    private static final List<String> visited = new ArrayList<>();
    private static final List<Double> fired = new ArrayList<>();
    private static CloseWithPartnerShootingOnlyOnceWithTurret auto;
    private static ShotSequenceController2026 shots;
    private static AutonomousShotCoordinator2026 coordinator;

    public static void main(String[] args) throws Exception {
        close("Close UP confirmation defaults to 100ms",CloseWithPartnerShootingOnlyOnceWithTurret.CLOSE_HIVE_UP_SETTLE_SECONDS,.1);
        close("Close search window remains 500ms",CloseWithPartnerShootingOnlyOnceWithTurret.CLOSE_HIVE_MAX_WAIT_SECONDS,.5);
        geometry();
        Field followerField=PedroComponent.class.getDeclaredField("_follower");followerField.setAccessible(true);
        Object previousFollower=followerField.get(null), oldServo=get(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake");
        Object oldController=get(TurretSubsystem2026.INSTANCE,"controller");
        Object oldFeeder=get(IntakeWithSensorsSubsystem2026.INSTANCE,"feederMotor");
        boolean pulses=LEDControlSubsystem2026.STAGE_PULSES_ENABLED;
        var alliance=GlobalRobotData.allianceSide;
        double timeout=CloseWithPartnerShootingOnlyOnceWithTurret.CLOSE_HIVE_MAX_WAIT_SECONDS;
        double settle=CloseWithPartnerShootingOnlyOnceWithTurret.CLOSE_HIVE_UP_SETTLE_SECONDS;
        try {
            LEDControlSubsystem2026.STAGE_PULSES_ENABLED=false;
            GlobalRobotData.allianceSide=GlobalRobotData.COLOR.RED;
            Class<?> unsafeClass=Class.forName("sun.misc.Unsafe");Field single=unsafeClass.getDeclaredField("theUnsafe");single.setAccessible(true);
            followerField.set(null,unsafeClass.getMethod("allocateInstance",Class.class).invoke(single.get(null),StationaryFollower.class));
            Servo servo=(Servo)Proxy.newProxyInstance(Servo.class.getClassLoader(),new Class<?>[]{Servo.class},(p,m,a)->{
                if(m.getReturnType()==double.class)return .5;if(m.getReturnType()==boolean.class)return false;if(m.getReturnType()==int.class)return 0;return null;
            });
            set(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake",servo);
            set(IntakeWithSensorsSubsystem2026.INSTANCE,"feederMotor",Proxy.newProxyInstance(
                    com.qualcomm.robotcore.hardware.DcMotorEx.class.getClassLoader(),
                    new Class<?>[]{com.qualcomm.robotcore.hardware.DcMotorEx.class},(p,m,a)->{
                        if(m.getReturnType()==double.class)return 0.;if(m.getReturnType()==int.class)return 0;
                        if(m.getReturnType()==boolean.class)return false;return null;
                    }));
            set(TurretSubsystem2026.INSTANCE,"controller",new TurretController2026(TurretController2026.Mode.CHASSIS_ONLY,new TurretController2026.Config(),null,0));
            for(String kind:new String[]{"UP","DOWN","STALE","WRONG_FACE","MISSING","PENDING"}) {
                AloneTurretLastShot2026Test.fixture(kind);
                auto=new CloseWithPartnerShootingOnlyOnceWithTurret();
                CloseWithPartnerShootingOnlyOnceWithTurret.CLOSE_HIVE_MAX_WAIT_SECONDS=kind.equals("PENDING")?10:0;
                CloseWithPartnerShootingOnlyOnceWithTurret.CLOSE_HIVE_UP_SETTLE_SECONDS=0;
                Command c=(Command)invoke(auto,"waitForCloseHiveUpOrTimeout");c.start();c.update();
                HiveUpWait2026 wait=(HiveUpWait2026)get(auto,"closeHiveWait");
                check("actual Close adapter opts into bounded UP grace",wait.describe().contains("up_grace=true"));
                if(kind.equals("PENDING")) {
                    c.stop(true);c.update();
                    check("cancel cannot authorize CLOSE",c.isDone()&&wait.getResult()==HiveUpWait2026.Result.CANCELLED&&!(boolean)invoke(auto,"thirdTipHiveReady"));
                } else {
                    check("camera check completes "+kind,c.isDone());
                    check("only fresh expected-face UP selects CLOSE "+kind,(boolean)invoke(auto,"thirdTipHiveReady")==kind.equals("UP"));
                    check("fallback flag matches decision "+kind,(boolean)get(auto,"fallbackToFar")!=kind.equals("UP"));
                    check("non-UP times out "+kind,kind.equals("UP")||wait.getResult()==HiveUpWait2026.Result.TIMED_OUT);
                }
            }
            roleControls(); routes(true); routes(false); farOnlyRoutes(false); farOnlyRoutes(true); parkWaitTiming();
        } finally {
            followerField.set(null,previousFollower);set(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake",oldServo);
            set(TurretSubsystem2026.INSTANCE,"controller",oldController);set(IntakeWithSensorsSubsystem2026.INSTANCE,"feederMotor",oldFeeder);LEDControlSubsystem2026.STAGE_PULSES_ENABLED=pulses;
            GlobalRobotData.allianceSide=alliance;
            CloseWithPartnerShootingOnlyOnceWithTurret.CLOSE_HIVE_MAX_WAIT_SECONDS=timeout;
            CloseWithPartnerShootingOnlyOnceWithTurret.CLOSE_HIVE_UP_SETTLE_SECONDS=settle;
            ShooterSubsystem2026.INSTANCE.stop();IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake();
        }
        System.out.println("Passed "+checks+" one-volley-partner turret auto checks.");
    }

    private static void geometry() throws Exception {
        var a=new CloseWithPartnerShootingOnlyOnceWithTurret();
        GEOMETRY.put("gardenPath",a.gardenintakeFromClose());GEOMETRY.put("gardenBackupPath",a.gardenBackup());GEOMETRY.put("gardenReturnPath",a.gardenReturn());
        GEOMETRY.put("gardenToFarPath",a.gardenToFarShooting());GEOMETRY.put("flowerFarPath",a.flowerFar());
        GEOMETRY.put("firstCloseReturnPath",a.closeShootingFromFlower());GEOMETRY.put("flowerNearPath",a.flowerNearFromClose());
        GEOMETRY.put("closeReturnPath",a.closeShootingFromFlower_2());GEOMETRY.put("parkingPath",a.parking());
        GEOMETRY.put("closeToFarPath",a.closeToFarShooting());GEOMETRY.put("parkingFromFarPath",a.parkingFromFar());
        GEOMETRY.put("farPartnerParkingPath",a.farPartnerPark());
        var far=new FarWithPartnerWithTurret();
        same("shoot-once Start matches Far With Partner",a.farPartnerPark().getPoint(0),far.flowerfar().getPoint(0));
        heading("shoot-once Start heading matches Far With Partner",a.farPartnerPark().getHeadingGoal(0),far.flowerfar().getHeadingGoal(0));
        same("shoot-once park matches Far With Partner",a.farPartnerPark().getPoint(1),far.farParking().getPoint(1));
        heading("shoot-once park heading matches Far With Partner",a.farPartnerPark().getHeadingGoal(1),far.farParking().getHeadingGoal(1));
        Path[] normal={a.gardenintakeFromClose(),a.gardenToFarShooting(),a.flowerFar(),a.closeShootingFromFlower(),a.flowerNearFromClose(),a.closeShootingFromFlower_2(),a.parking()};
        for(int i=1;i<normal.length;i++) {
            same("normal paths join "+i,normal[i-1].getPoint(1),normal[i].getPoint(0));
            heading("normal headings join "+i,normal[i-1].getHeadingGoal(1),normal[i].getHeadingGoal(0));
        }
        same("Close arrival joins fallback",a.closeShootingFromFlower().getPoint(1),a.closeToFarShooting().getPoint(0));
        same("fallback joins Far parking",a.closeToFarShooting().getPoint(1),a.parkingFromFar().getPoint(0));
        same("both branches end in same park",a.parking().getPoint(1),a.parkingFromFar().getPoint(1));
        heading("fallback starts at arrival heading",a.closeShootingFromFlower().getHeadingGoal(1),a.closeToFarShooting().getHeadingGoal(0));
        heading("fallback parking heading joins",a.closeToFarShooting().getHeadingGoal(1),a.parkingFromFar().getHeadingGoal(0));
        close("pasted near-flower Y",a.flowerNearFromClose().getPoint(1).getY(),45.63);
        heading("first CLOSE holds 90 initially",a.closeShootingFromFlower().getHeadingGoal(.6),Math.PI/2);
        heading("first CLOSE ends at 250",a.closeShootingFromFlower().getHeadingGoal(.9),Math.toRadians(250));
        heading("near flower turns early",a.flowerNearFromClose().getHeadingGoal(.25),Math.PI);
        for(Path path:GEOMETRY.values())for(int i=0;i<=100;i++) {
            Pose p=path.getPoint(i/100.);
            check("geometry remains finite/on field",Double.isFinite(p.getX())&&Double.isFinite(p.getY())&&p.getX()>=0&&p.getX()<=144&&p.getY()>=0&&p.getY()<=144);
        }
        for(Pose pose:new Pose[]{a.gardenintakeFromClose().getPose(0),a.gardenToFarShooting().endPose(),a.closeShootingFromFlower().endPose(),a.closeShootingFromFlower_2().endPose()}) {
            Method lookup=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);lookup.setAccessible(true);
            Object shot=lookup.invoke(null,pose);
            double bearing=Math.atan2((double)get(shot,"aimY")-pose.getY(),(double)get(shot,"aimX")-pose.getX());
            double relative=Math.toDegrees(wrap(bearing-pose.getHeading()-Math.PI));
            check("shooting point reachable within +/-90",Math.abs(relative)<=90);
        }
    }

    private static void roleControls() throws Exception {
        auto=new CloseWithPartnerShootingOnlyOnceWithTurret();
        check("default is existing close role",!(boolean)get(auto,"weAreShootOncePartner"));
        check("default parks immediately",!(boolean)get(auto,"waitUntil20ToPark"));
        select(false,false,false,true);
        check("left/right ignored in close role",!(boolean)get(auto,"waitUntil20ToPark"));
        StationaryFollower follower=(StationaryFollower)PedroComponent.follower();int before=follower.startingPoseWrites;
        select(true,false,false,false);
        check("Up selects shoot-once role",(boolean)get(auto,"weAreShootOncePartner"));
        same("Up initializes Far pose",follower.getPose(),auto.farPartnerPark().getPose(0));
        check("Up selects Far opening RPM",(double)invoke(auto,"openingFixedRpm")==CloseWithPartnerShootingOnlyOnceWithTurret.FAR_PARTNER_PRELOAD_RPM);
        select(true,false,false,false);
        check("held Up does not reset pose repeatedly",follower.startingPoseWrites==before+1);
        select(false,false,false,true);check("Right selects wait-to-park",(boolean)get(auto,"waitUntil20ToPark"));
        select(false,false,true,false);check("Left selects immediate park",!(boolean)get(auto,"waitUntil20ToPark"));
        select(false,true,false,false);check("Down returns to Close role",!(boolean)get(auto,"weAreShootOncePartner"));
        same("Down initializes Close pose",follower.getPose(),auto.gardenintakeFromClose().getPose(0));
        set(auto,"farPartnerParkAtSeconds",20.0);
        set(auto,"startPressedNanos",System.nanoTime()-19_900_000_000L);
        check("absolute park clock not reached at 19.9",!(boolean)invoke(auto,"farPartnerParkTimeReached"));
        set(auto,"startPressedNanos",System.nanoTime()-20_100_000_000L);
        check("absolute park clock reached at 20.1",(boolean)invoke(auto,"farPartnerParkTimeReached"));
        set(auto,"startPressedNanos",System.nanoTime()-24_000_000_000L);
        check("late shot does not add another 20-second wait",(boolean)invoke(auto,"farPartnerParkTimeReached"));
    }

    private static void select(boolean up,boolean down,boolean left,boolean right)throws Exception {
        Method m=auto.getClass().getDeclaredMethod("updatePlanSelections",boolean.class,boolean.class,boolean.class,boolean.class);
        m.setAccessible(true);m.invoke(auto,up,down,left,right);
    }

    private static void farOnlyRoutes(boolean delayed) throws Exception {
        auto=new CloseWithPartnerShootingOnlyOnceWithTurret();
        set(auto,"weAreShootOncePartner",true);set(auto,"waitUntil20ToPark",delayed);
        set(auto,"startPressedNanos",System.nanoTime());invoke(auto,"buildPaths");
        shots=(ShotSequenceController2026)get(auto,"shotSequence");coordinator=(AutonomousShotCoordinator2026)get(auto,"autonomousShots");
        visited.clear();fired.clear();walk((Command)invoke(auto,"autonomousSequence"));
        check("Far-only mode follows only its parking line",visited.equals(List.of("farPartnerParkingPath")));
        check("Far-only fires exactly one volley",fired.size()==1);
        close("Far-only uses independent Far preload RPM",fired.get(0),CloseWithPartnerShootingOnlyOnceWithTurret.FAR_PARTNER_PRELOAD_RPM);
        check("Far-only flywheel stops after feeding/parking",!ShooterSubsystem2026.INSTANCE.isEnabled());
        coordinator.cancel();
    }

    private static void parkWaitTiming() throws Exception {
        auto=new CloseWithPartnerShootingOnlyOnceWithTurret();
        shots=(ShotSequenceController2026)get(auto,"shotSequence");
        coordinator=(AutonomousShotCoordinator2026)get(auto,"autonomousShots");
        AutonomousShooterRpm2026 rpm=(AutonomousShooterRpm2026)get(auto,"shooterRpm");
        double oldGate=ShotSequenceController2026.GATE_OPEN_DELAY_SECONDS;
        try {
            ShotSequenceController2026.GATE_OPEN_DELAY_SECONDS=0;
            rpm.start(2945,false,null,true);shots.reset();shots.start();
            set(auto,"startPressedNanos",System.nanoTime()-10_000_000_000L);
            Command wait=(Command)invoke(auto,"waitForFarPartnerParkTime");wait.start();
            for(int i=0;i<12;i++)wait.update();
            check("delayed park does not stop an unfinished feed",!wait.isDone()&&shots.isActive()&&ShooterSubsystem2026.INSTANCE.isEnabled());
            set(shots,"feedStartNanos",System.nanoTime()-2_000_000_000L);shots.update();coordinator.update();
            for(int i=0;i<12;i++)wait.update();
            check("after feeding wheel is off while waiting for 20",!wait.isDone()&&!ShooterSubsystem2026.INSTANCE.isEnabled());
            check("gate is closed while parked waiting",!IntakeWithSensorsSubsystem2026.INSTANCE.isPreparingShotGate()&&!IntakeWithSensorsSubsystem2026.INSTANCE.isFeedingToShooter());
            set(auto,"startPressedNanos",System.nanoTime()-20_100_000_000L);
            for(int i=0;i<12&&!wait.isDone();i++)wait.update();
            check("actual waiting command releases at absolute clock",wait.isDone());
            coordinator.cancel();
        } finally {ShotSequenceController2026.GATE_OPEN_DELAY_SECONDS=oldGate;}
    }

    private static void routes(boolean close) throws Exception {
        Class<?> type=CloseWithPartnerShootingOnlyOnceWithTurret.class;
        Map<String,Object> saved=new LinkedHashMap<>();
        for(String f:RPM_FIELDS){saved.put(f,type.getField(f).get(null));type.getField(f).setDouble(null,2600+101*saved.size());}
        for(String f:new String[]{"USE_SHOT_MAP","USE_DISTANCE_BASED_RPM","USE_FIRST_SHOT_LOW_RPM_OVERRIDE"})saved.put(f,type.getField(f).get(null));
        try {
            type.getField("USE_SHOT_MAP").setBoolean(null,false);type.getField("USE_DISTANCE_BASED_RPM").setBoolean(null,false);type.getField("USE_FIRST_SHOT_LOW_RPM_OVERRIDE").setBoolean(null,true);
            auto=new CloseWithPartnerShootingOnlyOnceWithTurret();invoke(auto,"buildPaths");
            set(get(auto,"closeHiveWait"),"result",close?HiveUpWait2026.Result.VISION_UP_SETTLED:HiveUpWait2026.Result.TIMED_OUT);
            shots=(ShotSequenceController2026)get(auto,"shotSequence");coordinator=(AutonomousShotCoordinator2026)get(auto,"autonomousShots");
            IntakeWithSensorsSubsystem2026.INSTANCE.setBallCount(4);visited.clear();fired.clear();
            walk((Command)invoke(auto,"autonomousSequence"));
            List<String> expected=close?List.of("gardenPath","gardenToFarPath","flowerFarPath","firstCloseReturnPath","CHECK","flowerNearPath","closeReturnPath","parkingPath")
                    :List.of("gardenPath","gardenToFarPath","flowerFarPath","firstCloseReturnPath","CHECK","closeToFarPath","parkingFromFarPath");
            check("branch follows exact path/check order "+close,visited.equals(expected));
            String[] targets=close?new String[]{RPM_FIELDS[0],RPM_FIELDS[1],RPM_FIELDS[2],RPM_FIELDS[4]}:new String[]{RPM_FIELDS[0],RPM_FIELDS[1],RPM_FIELDS[3]};
            check("correct volley count "+close,fired.size()==targets.length);
            for(int i=0;i<targets.length;i++)close("volley RPM belongs to selected shot "+targets[i],fired.get(i),type.getField(targets[i]).getDouble(null));
        } finally {for(var e:saved.entrySet())type.getField(e.getKey()).set(null,e.getValue());coordinator.cancel();}
    }

    private static void walk(Command c) throws Exception {
        if(c instanceof FollowPath) {
            Object chain=get(c,"path");
            for(String field:GEOMETRY.keySet())if(get(auto,field)==chain){visited.add(field);return;}
            throw new AssertionError("unidentified production path");
        } else if(c instanceof IfElseCommand) {
            @SuppressWarnings("unchecked") Function0<Boolean> choose=(Function0<Boolean>)get(c,"condition");
            walk((Command)get(c,choose.invoke()?"trueCommand":"falseCommand"));
        } else if(c instanceof CommandGroup) {
            for(Command child:((CommandGroup)c).getCommands())walk(child);
        } else if(c instanceof InstantCommand || c instanceof AutonomousShotCoordinator2026.ShotCommand) {
            int before=shots.getSequenceCount();c.start();
            if(c instanceof AutonomousShotCoordinator2026.ShotCommand && shots.getSequenceCount()==before) {set(c,"ready",(BooleanSupplier)()->true);c.update();}
            if(shots.getSequenceCount()>before) {
                fired.add(ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm());
                set(shots,"active",false);set(shots,"endReason","FEED_TIMER_COMPLETE");coordinator.update();shots.cancel();
            }
        } else {
            if(c.getClass().getEnclosingClass()==CloseWithPartnerShootingOnlyOnceWithTurret.class)visited.add("CHECK");
            for(Field f:c.getClass().getDeclaredFields())if(Command.class.isAssignableFrom(f.getType())){f.setAccessible(true);Command child=(Command)f.get(c);if(child!=null)walk(child);}
        }
    }
    public static final class StationaryFollower extends Follower {
        private StationaryFollower(){super(null,null,null);}
        private Pose assignedStart;
        private int startingPoseWrites;
        @Override public Pose getPose(){return assignedStart==null?new Pose(42.92,14.34,Math.toRadians(250)):assignedStart;}
        @Override public void setStartingPose(Pose pose){assignedStart=pose.copy();startingPoseWrites++;}
        @Override public PathBuilder pathBuilder(){return new PathBuilder(this,Constants.pathConstraints);}
    }
    private static Object invoke(Object o,String n)throws Exception{Method m=o.getClass().getDeclaredMethod(n);m.setAccessible(true);return m.invoke(o);}
    private static Object get(Object o,String n)throws Exception{Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);return f.get(o);}
    private static void set(Object o,String n,Object v)throws Exception{Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);f.set(o,v);}
    private static double wrap(double x){return Math.atan2(Math.sin(x),Math.cos(x));}
    private static void heading(String n,double a,double b){check(n,Math.abs(wrap(a-b))<1e-7);}
    private static void same(String n,Pose a,Pose b){check(n,a.distanceFrom(b)<1e-7);}
    private static void close(String n,double a,double b){check(n,Math.abs(a-b)<1e-7);}
    private static void check(String n,boolean b){checks++;if(!b)throw new AssertionError(n);}
}

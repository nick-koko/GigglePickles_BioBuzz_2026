import java.lang.reflect.*;
import java.util.*;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.*;
import com.pedropathing.paths.*;
import com.qualcomm.robotcore.hardware.Servo;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.groups.CommandGroup;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.extensions.pedro.PedroComponent;
import kotlin.jvm.functions.Function0;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.util.TurretController2026;

/** Walk real command trees, skip driving/waits, and check actual targets with distinct sentinel RPMs. */
public final class PerShotRpm2026Test {
    private static int checks;
    private static List<Double> observed;
    private static ShotSequenceController2026 shots;
    private static AutonomousShotCoordinator2026 coordinator;
    private static final String[] ALONE={"SHOT_1_PRELOAD_RPM","SHOT_2_FAR_RPM","SHOT_3_FAR_RPM","SHOT_4_FAR_RPM","SHOT_4_CLOSE_RPM"};
    private static final String[] PARTNER={"SHOT_1_PRELOAD_RPM","HELP_SHOT_2_FAR_RPM","HELP_SHOT_3_CLOSE_RPM","TRUST_SHOT_2_CLOSE_RPM","TRUST_SHOT_3_CLOSE_RPM"};
    private static final String[] FAR={"SHOT_1_PRELOAD_RPM","SHOT_2_FAR_RPM","SHOT_3_CLOSE_RPM","SHOT_4_CLOSE_RPM"};
    private static final String[] FAR_TURRET={"SHOT_1_PRELOAD_RPM","SHOT_2_FAR_RPM","SHOT_3_CLOSE_RPM","SHOT_4_CLOSE_RPM","SHOT_3_FAR_FALLBACK_RPM"};
    public static void main(String[] args)throws Exception {
        Class<?>[] types={CloseShootingAlone.class,CloseShootingAloneWithTurret.class,CloseWithPartner.class,
                CloseWithPartnerWithTurret.class,FarWithPartner.class,FarWithPartnerWithTurret.class};
        Field follower=PedroComponent.class.getDeclaredField("_follower");follower.setAccessible(true);Object oldFollower=follower.get(null);
        boolean pulses=LEDControlSubsystem2026.STAGE_PULSES_ENABLED;
        Object flower=get(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake");
        Object turret=get(TurretSubsystem2026.INSTANCE,"controller");
        try {
            // Only getPose is used by RPM-selection actions. No follower constructor or hardware Init runs.
            Class<?> unsafeType=Class.forName("sun.misc.Unsafe");Field singleton=unsafeType.getDeclaredField("theUnsafe");singleton.setAccessible(true);
            Object stub=unsafeType.getMethod("allocateInstance",Class.class).invoke(singleton.get(null),StationaryFollower.class);
            follower.set(null,stub);LEDControlSubsystem2026.STAGE_PULSES_ENABLED=false;
            Servo servo=(Servo)Proxy.newProxyInstance(Servo.class.getClassLoader(),new Class<?>[]{Servo.class},(p,m,a)->{
                if(m.getReturnType()==double.class)return .5;if(m.getReturnType()==boolean.class)return false;if(m.getReturnType()==int.class)return 0;return null;
            });
            set(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake",servo);
            set(TurretSubsystem2026.INSTANCE,"controller",new TurretController2026(
                    TurretController2026.Mode.CHASSIS_ONLY,new TurretController2026.Config(),null,0));
            for(Class<?> type:types)checkAuto(type);
            for(double invalid:new double[]{0,-1,Double.NaN,Double.POSITIVE_INFINITY}) {
                boolean rejected=false;try{AutonomousShooterRpm2026.validateFixedTargets(2900,invalid);}catch(IllegalArgumentException expected){rejected=true;}
                check("invalid per-shot target rejected before Play",rejected);
            }
        } finally {set(TurretSubsystem2026.INSTANCE,"controller",turret);follower.set(null,oldFollower);LEDControlSubsystem2026.STAGE_PULSES_ENABLED=pulses;set(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake",flower);ShooterSubsystem2026.INSTANCE.stop();}
        System.out.println("Passed "+checks+" per-autonomous/per-volley fixed-RPM wiring checks.");
    }
    private static void checkAuto(Class<?> type)throws Exception {
        String name=type.getSimpleName();String[] fields=name.startsWith("CloseShootingAlone")?ALONE:name.startsWith("CloseWithPartner")?PARTNER:type==FarWithPartnerWithTurret.class?FAR_TURRET:FAR;
        Map<String,Object> saved=new LinkedHashMap<>();
        for(String field:fields)saved.put(field,type.getField(field).get(null));
        for(String flag:new String[]{"USE_SHOT_MAP","USE_DISTANCE_BASED_RPM","USE_FIRST_SHOT_LOW_RPM_OVERRIDE"})saved.put(flag,type.getField(flag).get(null));
        try {
            for(int i=0;i<fields.length;i++)type.getField(fields[i]).setDouble(null,2501+101*i);
            type.getField("USE_SHOT_MAP").setBoolean(null,false);type.getField("USE_DISTANCE_BASED_RPM").setBoolean(null,false);
            type.getField("USE_FIRST_SHOT_LOW_RPM_OVERRIDE").setBoolean(null,true);
            if(fields==ALONE){
                run(type,true,true,new String[]{fields[0],fields[1],fields[2],fields[3]});
                run(type,false,true,new String[]{fields[0],fields[1],fields[2],fields[4]});
            }else if(fields==PARTNER){
                run(type,true,true,new String[]{fields[0],fields[1],fields[2]});
                run(type,false,true,new String[]{fields[0],fields[3],fields[4]});
                run(type,false,false,new String[]{fields[0],fields[3]});
                if(type==CloseWithPartnerWithTurret.class) {
                    run(type,true,true,new String[]{fields[0],fields[3],fields[4]},true);
                    run(type,false,true,new String[]{fields[0],fields[1]},true);
                }
            }else{
                run(type,false,true,new String[]{fields[0],fields[1]});
                run(type,true,true,new String[]{fields[0],fields[1],fields[2],fields[3]});
                run(type,true,false,new String[]{fields[0],fields[1],fields[2]});
                if(type==FarWithPartnerWithTurret.class)run(type,true,true,new String[]{fields[0],fields[1],fields[4]},true);
            }
        } finally {for(var e:saved.entrySet())type.getField(e.getKey()).set(null,e.getValue());}
    }
    private static void run(Class<?> type,boolean option,boolean finalShot,String[] expected)throws Exception {
        run(type,option,finalShot,expected,false);
    }
    private static void run(Class<?> type,boolean option,boolean finalShot,String[] expected,boolean vision)throws Exception {
        Object auto=type.getConstructor().newInstance();String name=type.getSimpleName();
        for(Field f:type.getDeclaredFields())if(f.getType()==PathChain.class){f.setAccessible(true);f.set(auto,new PathChain(new Path(new BezierLine(new Pose(1,1),new Pose(2,2)))));}
        if(name.startsWith("CloseShootingAlone")){
            set(auto,name.endsWith("WithTurret")?"shootLastBallsFromFar":"shootGardenBallsFromFar",option);
            if(name.endsWith("WithTurret"))set(auto,"useLimelight",false);
        }else{
            set(auto,name.startsWith("Close")?"helpShootFar":"partnerOnlyShootsPreloads",option);
            set(auto,"startPressedNanos",finalShot?System.nanoTime():System.nanoTime()-30_000_000_000L);
        }
        if(type==CloseWithPartnerWithTurret.class) {
            set(auto,"useVisionPlan",vision);
            if(vision) set(get(auto,"partnerHiveWait"),"result",option
                    ?org.firstinspires.ftc.teamcode.util.HiveUpWait2026.Result.VISION_UP_SETTLED
                    :org.firstinspires.ftc.teamcode.util.HiveUpWait2026.Result.TIMED_OUT);
        }
        if(type==FarWithPartnerWithTurret.class) {
            set(get(auto,"closeHiveWait"),"result",vision
                    ?org.firstinspires.ftc.teamcode.util.HiveUpWait2026.Result.TIMED_OUT
                    :org.firstinspires.ftc.teamcode.util.HiveUpWait2026.Result.VISION_UP_SETTLED);
        }
        shots=(ShotSequenceController2026)get(auto,"shotSequence");coordinator=(AutonomousShotCoordinator2026)get(auto,"autonomousShots");
        observed=new ArrayList<>();ShooterSubsystem2026.INSTANCE.stop();IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake();IntakeWithSensorsSubsystem2026.INSTANCE.setBallCount(4);
        Method sequence=type.getDeclaredMethod("autonomousSequence");sequence.setAccessible(true);walk((Command)sequence.invoke(auto));
        check(name+" expected number of volleys "+Arrays.toString(expected),observed.size()==expected.length);
        for(int i=0;i<expected.length;i++)check(name+" volley "+(i+1)+" uses "+expected[i],Math.abs(observed.get(i)-type.getField(expected[i]).getDouble(null))<1e-8);
    }
    private static void walk(Command command)throws Exception {
        if(command instanceof IfElseCommand){
            @SuppressWarnings("unchecked") Function0<Boolean> condition=(Function0<Boolean>)get(command,"condition");
            walk((Command)get(command,condition.invoke()?"trueCommand":"falseCommand"));
        }else if(command instanceof CommandGroup){
            for(Command child:((CommandGroup)command).getCommands())walk(child);
        }else if(command instanceof InstantCommand || command instanceof AutonomousShotCoordinator2026.ShotCommand){
            int before=shots.getSequenceCount();command.start();
            if(command instanceof AutonomousShotCoordinator2026.ShotCommand && shots.getSequenceCount()==before) {
                // This route test skips readiness waits, just as it skips driving and camera waits.
                set(command,"ready",(java.util.function.BooleanSupplier)()->true); command.update();
            }
            if(shots.getSequenceCount()>before){
                observed.add(ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm());
                // Complete feeding independently of the path departure wait, as on the robot.
                set(shots,"active",false);set(shots,"endReason","FEED_TIMER_COMPLETE");coordinator.update();shots.cancel();
            }
        }else{
            // Collection wrappers contain a child command; custom driving and camera commands are skipped.
            for(Field f:command.getClass().getDeclaredFields())if(Command.class.isAssignableFrom(f.getType())){
                f.setAccessible(true);Command child=(Command)f.get(command);if(child!=null)walk(child);
            }
        }
    }
    public static final class StationaryFollower extends Follower {
        private StationaryFollower(){super(null,null,null);}
        @Override public Pose getPose(){return new Pose(35,120,Math.toRadians(125));}
    }
    private static Object get(Object target,String name)throws Exception {Field f=target.getClass().getDeclaredField(name);f.setAccessible(true);return f.get(target);}
    private static void set(Object target,String name,Object value)throws Exception {Field f=target.getClass().getDeclaredField(name);f.setAccessible(true);f.set(target,value);}
    private static void check(String label,boolean condition){checks++;if(!condition)throw new AssertionError(label);}
}

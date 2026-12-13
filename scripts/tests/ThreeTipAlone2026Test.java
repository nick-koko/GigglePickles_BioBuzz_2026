import java.lang.reflect.*;
import java.util.*;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.*;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.*;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.groups.CommandGroup;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.extensions.pedro.*;
import kotlin.jvm.functions.Function0;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.util.*;

/** Exercise actual mode selection, command branches, per-volley RPMs and early-full departure. */
public final class ThreeTipAlone2026Test {
    static int checks;
    static CloseShootingAloneWithTurret auto;
    static ShotSequenceController2026 shots;
    static AutonomousShotCoordinator2026 coordinator;
    static final List<String> paths=new ArrayList<>();
    static final List<Double> rpms=new ArrayList<>();
    static final String[] RPM_FIELDS={"SHOT_1_PRELOAD_RPM","SHOT_2_FAR_RPM","SHOT_3_FAR_RPM",
            "SHOT_4_FAR_RPM","SHOT_4_CLOSE_RPM","THREE_TIP_SHOT_3_FAR_FLOWER_RPM","THREE_TIP_SHOT_5_CLOSE_RPM"};
    static StationaryFollower follower;

    public static void main(String[] args)throws Exception {
        controls(); geometry();
        Field ff=PedroComponent.class.getDeclaredField("_follower");ff.setAccessible(true);
        Object oldFollower=ff.get(null),oldFlower=get(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake"),
                oldFeeder=get(IntakeWithSensorsSubsystem2026.INSTANCE,"feederMotor"),oldController=get(TurretSubsystem2026.INSTANCE,"controller");
        boolean pulses=LEDControlSubsystem2026.STAGE_PULSES_ENABLED;
        Map<String,Double> saved=new LinkedHashMap<>();
        try {
            Class<?> u=Class.forName("sun.misc.Unsafe");Field uf=u.getDeclaredField("theUnsafe");uf.setAccessible(true);
            follower=(StationaryFollower)u.getMethod("allocateInstance",Class.class).invoke(uf.get(null),StationaryFollower.class);
            follower.pose=new Pose(42.924,14.3419,Math.toRadians(250));ff.set(null,follower);
            set(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake",fake(Servo.class));
            set(IntakeWithSensorsSubsystem2026.INSTANCE,"feederMotor",fake(DcMotorEx.class));
            set(TurretSubsystem2026.INSTANCE,"controller",new TurretController2026(TurretController2026.Mode.CHASSIS_ONLY,new TurretController2026.Config(),null,0));
            LEDControlSubsystem2026.STAGE_PULSES_ENABLED=false;
            for(String field:RPM_FIELDS){saved.put(field,CloseShootingAloneWithTurret.class.getField(field).getDouble(null));
                CloseShootingAloneWithTurret.class.getField(field).setDouble(null,2600+saved.size()*101);}
            for(boolean three:new boolean[]{false,true})for(boolean far:new boolean[]{false,true})for(boolean vision:new boolean[]{false,true}) {
                auto=new CloseShootingAloneWithTurret();invoke(auto,"buildPaths");
                set(auto,"threeTipAlone",three);set(auto,"shootLastBallsFromFar",far);set(auto,"useLimelight",vision);
                shots=(ShotSequenceController2026)get(auto,"shotSequence");coordinator=(AutonomousShotCoordinator2026)get(auto,"autonomousShots");
                IntakeWithSensorsSubsystem2026.INSTANCE.setBallCount(0);paths.clear();rpms.clear();
                walk((Command)invoke(auto,"autonomousSequence"));
                List<String> expected=new ArrayList<>(List.of("gardenPath","gardenBackupPath","gardenReturnPath","gardenToFarPath","flowerFarPath"));
                if(three) {
                    expected.addAll(List.of("partnerPickupPath","partnerCloseReturnPath"));
                    if(far)expected.addAll(List.of("closeToFarPath","parkingFromFarPath"));
                    else expected.addAll(List.of("threeTipFlowerNearPath","threeTipCloseReturnPath","threeTipParkingPath"));
                } else {
                    expected.addAll(List.of("farReturnPath","flowerNearPath"));
                    if(vision){expected.add("closeReturnPath");if(far)expected.add("closeToFarPath");}
                    else expected.add(far?"lastFarReturnPath":"closeReturnPath");
                    expected.add(far?"parkingFromFarPath":"parkingPath");
                }
                check("correct route three="+three+" far="+far+" vision="+vision+" actual="+paths,paths.equals(expected));
                List<String> targets=new ArrayList<>(List.of(RPM_FIELDS[0],RPM_FIELDS[1],three?RPM_FIELDS[5]:RPM_FIELDS[2],far?RPM_FIELDS[3]:RPM_FIELDS[4]));
                if(three&&!far)targets.add(RPM_FIELDS[6]);
                check("volley count",rpms.size()==targets.size());
                for(int i=0;i<targets.size();i++)near("independent RPM "+targets.get(i),rpms.get(i),CloseShootingAloneWithTurret.class.getField(targets.get(i)).getDouble(null));
                coordinator.cancel();
            }
            earlyFullAndSlowdown();
        } finally {
            for(var e:saved.entrySet())CloseShootingAloneWithTurret.class.getField(e.getKey()).setDouble(null,e.getValue());
            ff.set(null,oldFollower);set(FlowerIntakeSubsystem2026.INSTANCE,"flowerIntake",oldFlower);
            set(IntakeWithSensorsSubsystem2026.INSTANCE,"feederMotor",oldFeeder);set(TurretSubsystem2026.INSTANCE,"controller",oldController);
            LEDControlSubsystem2026.STAGE_PULSES_ENABLED=pulses;
        }
        System.out.println("Passed "+checks+" Three Tip Alone checks.");
    }

    static void controls()throws Exception {
        var a=new CloseShootingAloneWithTurret();check("standard by default",!(boolean)get(a,"threeTipAlone"));
        Method m=a.getClass().getDeclaredMethod("updateThreeTipSelection",boolean.class);m.setAccessible(true);
        m.invoke(a,true);check("Y enables",(boolean)get(a,"threeTipAlone"));
        m.invoke(a,true);check("held Y only toggles once",(boolean)get(a,"threeTipAlone"));
        m.invoke(a,false);m.invoke(a,true);check("second press disables",!(boolean)get(a,"threeTipAlone"));
        check("Y preserves Limelight default",(boolean)get(a,"useLimelight"));
        check("Y preserves manual Far default",(boolean)get(a,"shootLastBallsFromFar"));
    }
    static void geometry() {
        var a=new CloseShootingAloneWithTurret();
        Path[] route={a.gardenintakeFromClose(),a.gardenToFarShooting(),a.flowerFar(),a.farPartnerPickup(),a.closeShootingFromPartnerPickup(),
                a.threeTipFlowerNearFromClose(),a.threeTipCloseShootingFromFlower(),a.threeTipParking()};
        for(int i=1;i<route.length;i++){
            check("continuous position "+i,route[i-1].endPose().distanceFrom(route[i].getPose(0))<1e-7);
            angle("continuous heading "+i,route[i-1].getHeadingGoal(1),route[i].getHeadingGoal(0));
        }
        for(Path p:route)for(int i=0;i<=100;i++){
            Pose s=p.getPoint(i/100.);check("finite on-field route",Double.isFinite(s.getX())&&Double.isFinite(s.getY())&&s.getX()>=0&&s.getX()<=144&&s.getY()>=0&&s.getY()<=144);
            check("finite heading",Double.isFinite(p.getHeadingGoal(i/100.)));
        }
        near("Far flower uses FarWithPartner RPM",CloseShootingAloneWithTurret.THREE_TIP_SHOT_3_FAR_FLOWER_RPM,FarWithPartnerWithTurret.SHOT_2_FAR_RPM);
        angle("partner turn complete",a.farPartnerPickup().getHeadingGoal(.5836),Math.PI/2);
        angle("partner return initially holds 90",a.closeShootingFromPartnerPickup().getHeadingGoal(.4498),Math.PI/2);
        check("same park destination",a.threeTipParking().endPose().distanceFrom(a.parking().endPose())<1e-7);
    }
    static void earlyFullAndSlowdown()throws Exception {
        auto=new CloseShootingAloneWithTurret();invoke(auto,"buildPaths");
        PathChain pickup=(PathChain)get(auto,"partnerPickupPath");check("pickup has slowdown callback",pickup.getCallbacks().size()==1);
        pickup.getCallbacks().get(0).run();near("callback applies garden-like power",follower.lastPower,CloseShootingAloneWithTurret.PARTNER_PICKUP_SLOW_POWER);
        follower.pose=new Pose(10,110,Math.toRadians(270));
        PathChain actual=(PathChain)invoke(auto,"partnerCloseReturnFromCurrent");
        check("early-full departure uses actual position",actual.firstPath().getPoint(0).distanceFrom(follower.pose)<1e-7);
        angle("early-full departure uses actual heading",actual.firstPath().getHeadingGoal(0),follower.pose.getHeading());
        check("early-full still reaches Close",actual.endPose().distanceFrom(auto.closeShootingFromPartnerPickup().endPose())<1e-7);
        Command collect=(Command)invoke(auto,"threeTipCollectPartner");
        IntakeWithSensorsSubsystem2026.INSTANCE.setBallCount(0);collect.start();
        int before=follower.breaks;IntakeWithSensorsSubsystem2026.INSTANCE.setBallCount(4);collect.update();
        check("four balls abort collection without waiting",collect.isDone()&&follower.breaks>before);
        collect.stop(true);
        invoke(auto,"validatePartnerPickupSettings");
        double old=CloseShootingAloneWithTurret.PARTNER_PICKUP_SLOW_POWER;
        try {CloseShootingAloneWithTurret.PARTNER_PICKUP_SLOW_POWER=Double.NaN;
            try{invoke(auto,"validatePartnerPickupSettings");throw new AssertionError("NaN should fail Init");}
            catch(InvocationTargetException expected){check("invalid config fails Init",expected.getCause() instanceof IllegalArgumentException);}
        } finally {CloseShootingAloneWithTurret.PARTNER_PICKUP_SLOW_POWER=old;}
    }
    static void walk(Command c)throws Exception {
        if(c instanceof FollowPath){Object chain=get(c,"path");for(Field f:auto.getClass().getDeclaredFields())if(f.getType()==PathChain.class){f.setAccessible(true);if(f.get(auto)==chain){paths.add(f.getName());return;}}throw new AssertionError("unidentified path");}
        else if(c instanceof IfElseCommand){@SuppressWarnings("unchecked") Function0<Boolean> choose=(Function0<Boolean>)get(c,"condition");walk((Command)get(c,choose.invoke()?"trueCommand":"falseCommand"));}
        else if(c instanceof CommandGroup){for(Command child:((CommandGroup)c).getCommands())walk(child);}
        else if(c instanceof InstantCommand || c instanceof AutonomousShotCoordinator2026.ShotCommand){
            int before=shots.getSequenceCount();c.start();
            if(c instanceof AutonomousShotCoordinator2026.ShotCommand && shots.getSequenceCount()==before){set(c,"ready",(BooleanSupplier)()->true);c.update();}
            if(shots.getSequenceCount()>before){rpms.add(ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm());set(shots,"active",false);set(shots,"endReason","FEED_TIMER_COMPLETE");coordinator.update();shots.cancel();}
        } else {
            // The camera adapter is tested separately; preserve the chosen live result here.
            if(c.name().equals("Check CLOSE hive before final volley"))return;
            for(Field f:c.getClass().getDeclaredFields()){
                f.setAccessible(true);
                if(Supplier.class.isAssignableFrom(f.getType()) && f.getName().contains("actualPath")){paths.add("partnerCloseReturnPath");return;}
                if(Command.class.isAssignableFrom(f.getType())){Command child=(Command)f.get(c);if(child!=null)walk(child);}
            }
        }
    }
    public static final class StationaryFollower extends Follower {
        Pose pose;double lastPower;int breaks;
        private StationaryFollower(){super(null,null,null);}
        @Override public Pose getPose(){return pose;}
        @Override public PathBuilder pathBuilder(){return new PathBuilder(this,Constants.pathConstraints);}
        @Override public void setMaxPowerScaling(double p){lastPower=p;}
        @Override public void breakFollowing(){breaks++;}
    }
    static Object fake(Class<?> type){return Proxy.newProxyInstance(type.getClassLoader(),new Class<?>[]{type},(p,m,a)->{
        if(m.getReturnType()==double.class)return .5;if(m.getReturnType()==int.class)return 0;if(m.getReturnType()==boolean.class)return false;return null;});}
    static Object invoke(Object o,String n)throws Exception{Method m=o.getClass().getDeclaredMethod(n);m.setAccessible(true);return m.invoke(o);}
    static Object get(Object o,String n)throws Exception{Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);return f.get(o);}
    static void set(Object o,String n,Object v)throws Exception{Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);f.set(o,v);}
    static void check(String s,boolean b){checks++;if(!b)throw new AssertionError(s);}
    static void near(String s,double a,double b){check(s,Math.abs(a-b)<1e-7);}
    static void angle(String s,double a,double b){near(s,Math.atan2(Math.sin(a-b),Math.cos(a-b)),0);}
}

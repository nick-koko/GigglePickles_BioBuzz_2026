import java.lang.reflect.*;
import java.util.*;
import java.util.function.*;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.groups.SequentialGroup;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.subsystems.*;

/** Actual paths plus the production deadline wrapper, with fake commands and no robot hardware. */
public final class FarPartnerTurretAuto2026Test {
    private static int checks;
    public static void main(String[] args) throws Exception {
        FarWithPartnerWithTurret auto = new FarWithPartnerWithTurret();
        CloseWithPartnerWithTurret close = new CloseWithPartnerWithTurret();
        Path first=auto.flowerfar();
        close("pasted start Y",first.getPoint(0).getY(),132);
        close("pasted start X",first.getPoint(0).getX(),62.5);
        heading("start heading faces the opposite direction",first.getHeadingGoal(0),Math.toRadians(90));
        sameLocation("opening stays at Start",first.getPoint(0),auto.farShootingFromStart().getPoint(0));
        heading("opening chassis stays at Start heading",first.getHeadingGoal(0),Math.toRadians(90));
        Path[] nominal={first,auto.closeFlowerFromHive(),auto.closeShootingFromFlower(),
                auto.gardenFromCloseShooting(),auto.closeToFarShooting(),auto.farParkingAfterFallback(),auto.throughHive(),auto.gardenFromHive(),
                auto.gardenBackup(),auto.gardenReturn(),auto.closeShoot2(),auto.flowerNearFromClose(),
                auto.closeShoot3FromFlowerNear(),auto.farParkingFromClose(),
                auto.farParkingFromFlowerNear(),auto.farParking()};
        for(Path path:nominal) finite(path);
        joined(auto.flowerfar(),auto.throughHive());joined(auto.throughHive(),auto.gardenFromHive());
        joined(auto.gardenFromHive(),auto.gardenBackup());joined(auto.gardenBackup(),auto.gardenReturn());
        joined(auto.gardenReturn(),auto.closeShoot2());joined(auto.closeShoot2(),auto.flowerNearFromClose());
        joined(auto.flowerNearFromClose(),auto.closeShoot3FromFlowerNear());
        joined(auto.closeShoot3FromFlowerNear(),auto.farParkingFromClose());
        sameLocation("near flower directly joins parking curve",auto.flowerNearFromClose().getPoint(1),auto.farParkingFromFlowerNear().getPoint(0));
        joined(auto.flowerfar(),auto.farParking());
        sameLocation("garden pickup matches current close turret",auto.gardenFromHive().getPoint(1),close.gardenintakeFromClose().getPoint(1));
        samePath("garden backup matches",auto.gardenBackup(),close.gardenBackup());
        samePath("garden return matches",auto.gardenReturn(),close.gardenReturn());
        samePath("looping garden departure matches",auto.closeShoot2(),close.closeShoot2());
        List<Pose> gardenControls=auto.gardenFromHive().getControlPoints();
        List<Pose> closeControls=close.gardenintakeFromClose().getControlPoints();
        sameLocation("garden control 1",gardenControls.get(1),closeControls.get(1));
        sameLocation("garden control 2",gardenControls.get(2),closeControls.get(2));
        heading("garden intake direction",auto.gardenFromHive().getHeadingGoal(1),Math.toRadians(270));
        sameLocation("far flower matches Alone",auto.flowerfar().getPoint(1),new CloseShootingAloneWithTurret().flowerFar().getPoint(1));
        Path[] actualApproach=auto.gardenApproachPathsFrom(auto.flowerfar().endPose(),true);
        check("normal approach has transit and garden without retreat",actualApproach.length==2);
        samePath("runtime transit matches pasted heading edits",actualApproach[0],auto.throughHive());
        samePath("runtime garden matches visualizer",actualApproach[1],auto.gardenFromHive());
        for(double t:new double[]{0,.1673,.5,.99,1}) heading("transit holds pasted 90 degree heading",auto.throughHive().getHeadingGoal(t),Math.toRadians(90));
        close("pasted transit endpoint X",auto.throughHive().endPose().getX(),55.9669);
        close("pasted transit endpoint Y",auto.throughHive().endPose().getY(),45.3394);
        heading("close flower finishes rotation by pasted progress",auto.closeFlowerFromHive().getHeadingGoal(.4093),Math.PI);
        Path aloneReturn=new CloseShootingAloneWithTurret().closeShootingFromFlower();
        close("updated close flower return starts at Y=49",auto.closeShootingFromFlower().getPoint(0).getY(),49);
        for(int i=1;i<aloneReturn.getControlPoints().size();i++)sameLocation("return retains Alone controls/end",auto.closeShootingFromFlower().getControlPoints().get(i),aloneReturn.getControlPoints().get(i));
        for(double t:new double[]{0,.25,.5,.75,1})heading("return retains Alone heading interpolation",auto.closeShootingFromFlower().getHeadingGoal(t),aloneReturn.getHeadingGoal(t));
        for(double t:new double[]{0,.25,.5,.75,1})
            heading("parking uses pasted linear heading",auto.farParkingFromClose().getHeadingGoal(t),Math.toRadians(250+110*t));
        for(Path shot:new Path[]{first,auto.flowerfar(),auto.closeShoot2(),auto.closeShoot3FromFlowerNear()}) {
            Pose p=shot.getPoint(1); double target=Math.atan2(AutonomousShooterRpm2026.shotMapAimY(p)-p.getY(),AutonomousShooterRpm2026.shotMapAimX(p)-p.getX());
            double relative=Math.toDegrees(wrap(target-shot.getHeadingGoal(1)-Math.toRadians(TurretSubsystem2026.ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES)));
            check("goal reachable at every shooting pose",relative>=TurretSubsystem2026.MIN_ANGLE_DEGREES && relative<=TurretSubsystem2026.MAX_ANGLE_DEGREES);
        }
        Pose startPose=first.getPose(0);
        double startAim=Math.atan2(AutonomousShooterRpm2026.shotMapAimY(startPose)-startPose.getY(),
                AutonomousShooterRpm2026.shotMapAimX(startPose)-startPose.getX());
        double startRelative=Math.toDegrees(wrap(startAim-startPose.getHeading()-Math.toRadians(TurretSubsystem2026.ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES)));
        check("stationary Start shot is within turret range",startRelative>=TurretSubsystem2026.MIN_ANGLE_DEGREES&&startRelative<=TurretSubsystem2026.MAX_ANGLE_DEGREES);
        for(Pose p:new Pose[]{new Pose(46.72,128.8,Math.toRadians(90)),new Pose(14,45.633,Math.PI),
                new Pose(7.5,6.33,Math.toRadians(270)),new Pose(42.924,14.3419,Math.toRadians(250)),
                new Pose(60,78,Math.toRadians(270)),new Pose(63,134,Math.toRadians(90))}) {
            for(boolean down:new boolean[]{false,true}) {
                Path[] park=auto.parkingPathsFrom(p,down);
                sameLocation("deadline park starts at current pose",park[0].getPoint(0),p);
                sameLocation("deadline park reaches far parking box",park[park.length-1].getPoint(1),auto.farParking().getPoint(1));
                Path[] noFlowerPark=auto.parkingPathsFrom(p,false);
                check("flower state adds no retreat to deadline parking",park.length==noFlowerPark.length);
                for(int i=0;i<park.length;i++)samePath("direct deadline parking geometry",park[i],noFlowerPark[i]);
                for(int i=0;i<park.length;i++){finite(park[i]);if(i>0)joined(park[i-1],park[i]);}
                Path[] shoot=auto.closeShotPathsFrom(p,down);
                sameLocation("early full load shoots from actual departure",shoot[0].getPoint(0),p);
                sameLocation("early full load reaches close shot without garden waypoint",shoot[shoot.length-1].getPoint(1),auto.closeShoot2().getPoint(1));
                for(int i=0;i<shoot.length;i++){finite(shoot[i]);if(i>0)joined(shoot[i-1],shoot[i]);}
            }
        }
        Path[] fromGarden=auto.closeShotPathsFrom(auto.gardenFromHive().endPose(),false);
        samePath("nominal full garden retains tuned exit loop",fromGarden[0],auto.closeShoot2());
        for(Path nominalPark:new Path[]{auto.farParkingFromClose(),auto.farParkingFromFlowerNear()}) {
            Path[] actual=auto.normalParkingPathsFrom(new PathChain(nominalPark),nominalPark.getPose(0),false);
            samePath("normal parking retains original curve",actual[0],nominalPark);
        }
        joined(auto.throughHive(),auto.closeFlowerFromHive());
        joined(auto.closeFlowerFromHive(),auto.closeShootingFromFlower());
        joined(auto.closeShootingFromFlower(),auto.gardenFromCloseShooting());
        joined(auto.gardenFromCloseShooting(),auto.gardenBackup());
        joined(auto.closeShootingFromFlower(),auto.closeToFarShooting());
        joined(auto.closeToFarShooting(),auto.farParkingAfterFallback());
        joined(auto.gardenFromCloseShooting(),auto.farParkingAfterGarden());
        joined(auto.gardenReturn(),auto.farParkingAfterGarden());
        Path[] nearReturn=auto.nearFlowerCloseShotPathsFrom(auto.closeFlowerFromHive().endPose(),true);
        check("close flower return has just one direct curve",nearReturn.length==1);
        samePath("normal near return matches nominal",nearReturn[0],auto.closeShootingFromFlower());
        samePath("contact-limited near return retains Close Alone curve",auto.nearFlowerCloseShotPathsFrom(new Pose(14,48,Math.PI),true)[0],auto.closeShootingFromFlower());
        Path[] gardenAfterClose=auto.gardenApproachPathsFrom(auto.closeShootingFromFlower().endPose(),false);
        check("new garden approach does not repeat FAR transit",gardenAfterClose.length==1);
        samePath("actual garden after CLOSE matches new route",gardenAfterClose[0],auto.gardenFromCloseShooting());
        for(int i=0;i<=100;i++)check("FAR fallback stays in left corridor",auto.closeToFarShooting().getPoint(i/100.).getX()<=43);
        for(Field field:auto.getClass().getDeclaredFields())if(field.getType()==PathChain.class) {
            field.setAccessible(true);field.set(auto,new PathChain(new Path(new com.pedropathing.geometry.BezierLine(new Pose(0,0),new Pose(1,1)))));
        }
        Command opening=(Command)invoke(auto,"shootPreloadsAfterDelay");
        check("opening never follows a chassis path",!containsDrive(opening));
        Command route=(Command)invoke(auto,"closeFlowerThenGarden");
        Command[] steps=((dev.nextftc.core.commands.groups.CommandGroup)route).getCommands();
        Object branch=steps[steps.length-1];
        Command ready=(Command)get(branch,"trueCommand"),fallback=(Command)get(branch,"falseCommand");
        // Runtime path suppliers are lazy; nominal path order is checked by the exporter tests.
        check("failed check skips garden collection",countNamed(fallback,"Autonomous collect until full")==0);
        check("UP branch collects garden exactly once",countNamed(ready,"Autonomous collect until full")==1);
        check("UP garden branch does not recheck the camera",countNamed(ready,"Check CLOSE hive after close flower")==0);
        long hiveChecks=Arrays.stream(steps).filter(c->c.name().equals("Check CLOSE hive after close flower")).count();
        check("one camera check before the close-flower volley",hiveChecks==1);
        Method due=FarWithPartnerWithTurret.class.getDeclaredMethod("shouldStartDeadlinePark",double.class,boolean.class);due.setAccessible(true);
        check("no early abort at 26.99",!(boolean)due.invoke(null,26.99,false));
        check("park at exactly 27",(boolean)due.invoke(null,27.,false));
        check("park after deadline",(boolean)due.invoke(null,29.,false));
        check("do not restart existing park",!(boolean)due.invoke(null,29.,true));
        for(String phase:new String[]{"turret initialization","partner delay","spinup","flower pickup","garden approach","garden backup","garden return","turret aim","close-hive check","feeding"}) deadlineInterrupt(phase);
        deadlineAtStart();normalCompletion();stopDoesNotPark();parkingNotRestarted();delayedFlowerRaise(auto);closeFlowerLoweringCallback(auto);
        System.out.println("Passed "+checks+" far-partner turret path/deadline checks.");
    }
    private static Object invoke(Object target,String name)throws Exception {Method m=target.getClass().getDeclaredMethod(name);m.setAccessible(true);return m.invoke(target);}
    private static Object get(Object target,String name)throws Exception {Field f=target.getClass().getDeclaredField(name);f.setAccessible(true);return f.get(target);}
    private static boolean containsDrive(Command c)throws Exception {
        if(c instanceof dev.nextftc.extensions.pedro.FollowPath)return true;
        if(c instanceof dev.nextftc.core.commands.groups.CommandGroup)for(Command child:((dev.nextftc.core.commands.groups.CommandGroup)c).getCommands())if(containsDrive(child))return true;
        return false;
    }
    private static int countNamed(Command c,String name)throws Exception {
        int result=c.name().equals(name)?1:0;
        if(c instanceof dev.nextftc.core.commands.groups.CommandGroup) {
            for(Command child:((dev.nextftc.core.commands.groups.CommandGroup)c).getCommands())result+=countNamed(child,name);
        } else for(Field f:c.getClass().getDeclaredFields())if(Command.class.isAssignableFrom(f.getType())) {
            f.setAccessible(true);Command child=(Command)f.get(c);if(child!=null)result+=countNamed(child,name);
        }
        return result;
    }
    private static void delayedFlowerRaise(FarWithPartnerWithTurret auto)throws Exception {
        Object flower=FlowerIntakeSubsystem2026.INSTANCE;
        Object originalServo=get(flower,"flowerIntake"),originalPosition=get(flower,"position");
        int[] writes={0};
        com.qualcomm.robotcore.hardware.Servo servo=(com.qualcomm.robotcore.hardware.Servo)Proxy.newProxyInstance(
                com.qualcomm.robotcore.hardware.Servo.class.getClassLoader(),new Class<?>[]{com.qualcomm.robotcore.hardware.Servo.class},
                (p,m,a)->{if(m.getName().equals("setPosition"))writes[0]++;if(m.getReturnType()==double.class)return 0.;if(m.getReturnType()==int.class)return 0;if(m.getReturnType()==boolean.class)return false;return null;});
        try {
            set(flower,"flowerIntake",servo);set(flower,"position",FlowerIntakeSubsystem2026.Position.DOWN);
            close("flower raise default matches Alone",FarWithPartnerWithTurret.FLOWER_RAISE_DELAY_SECONDS,.5);
            Command delayed=(Command)invoke(auto,"raiseFlowerAfterDelay");
            Command[] steps=((dev.nextftc.core.commands.groups.CommandGroup)delayed).getCommands();
            check("raise follows a timer",steps.length==2&&steps[0] instanceof dev.nextftc.core.commands.delays.Delay);
            Method aloneReturn=CloseShootingAloneWithTurret.class.getDeclaredMethod("returnFromFlower",PathChain.class);aloneReturn.setAccessible(true);
            Command alone=(Command)aloneReturn.invoke(new CloseShootingAloneWithTurret(),new PathChain(auto.closeShootingFromFlower()));
            Command aloneSequence=((dev.nextftc.core.commands.groups.CommandGroup)alone).getCommands()[1];
            Command aloneDelay=((dev.nextftc.core.commands.groups.CommandGroup)aloneSequence).getCommands()[0];
            check("raise duration equals Close Alone's actual command",get(steps[0],"time").equals(get(aloneDelay,"time")));
            delayed.start();for(int i=0;i<3;i++)delayed.update();
            advanceDelay(steps[0],.2);
            for(int i=0;i<3;i++)delayed.update();
            check("servo stays down before 0.5 seconds",writes[0]==0&&FlowerIntakeSubsystem2026.INSTANCE.getPosition()==FlowerIntakeSubsystem2026.Position.DOWN);
            advanceDelay(steps[0],.4);
            for(int i=0;i<8&&!delayed.isDone();i++)delayed.update();
            check("timer raises the servo once after 0.5 seconds",writes[0]==1&&FlowerIntakeSubsystem2026.INSTANCE.getPosition()==FlowerIntakeSubsystem2026.Position.UP);
            delayed.stop(false);
            writes[0]=0;set(flower,"position",FlowerIntakeSubsystem2026.Position.DOWN);
            Command interrupted=(Command)invoke(auto,"raiseFlowerAfterDelay");
            Command delay=((dev.nextftc.core.commands.groups.CommandGroup)interrupted).getCommands()[0];
            boolean[] due={false};Probe park=new Probe("park",new ArrayList<>());
            Command deadline=wrapper(interrupted,()->park,()->due[0],()->{});
            deadline.start();for(int i=0;i<3;i++)deadline.update();
            due[0]=true;deadline.update();
            advanceDelay(delay,1);
            for(int i=0;i<5;i++)deadline.update();
            check("deadline cancellation prevents the previous delayed raise",writes[0]==0&&park.starts==1);
            deadline.stop(true);
        } finally {set(flower,"flowerIntake",originalServo);set(flower,"position",originalPosition);}
    }
    private static void advanceDelay(Command delay,double seconds)throws Exception {
        // Shift the real monotonic mark into the past; no sleeping or wall-clock timing.
        Method subtract=Class.forName("kotlin.time.ComparableTimeMark").getMethod("minus-LRDsOJo",long.class);
        long duration=(long)get(new dev.nextftc.core.commands.delays.Delay(seconds),"time");
        set(delay,"startTime",subtract.invoke(get(delay,"startTime"),duration));
    }
    private static void closeFlowerLoweringCallback(FarWithPartnerWithTurret auto)throws Exception {
        Field followerField=dev.nextftc.extensions.pedro.PedroComponent.class.getDeclaredField("_follower");followerField.setAccessible(true);
        Object previousFollower=followerField.get(null),flower=FlowerIntakeSubsystem2026.INSTANCE;
        Object originalServo=get(flower,"flowerIntake"),originalPosition=get(flower,"position");
        int[] writes={0};
        com.qualcomm.robotcore.hardware.Servo servo=(com.qualcomm.robotcore.hardware.Servo)Proxy.newProxyInstance(
                com.qualcomm.robotcore.hardware.Servo.class.getClassLoader(),new Class<?>[]{com.qualcomm.robotcore.hardware.Servo.class},
                (p,m,a)->{if(m.getName().equals("setPosition"))writes[0]++;if(m.getReturnType()==double.class)return 0.;if(m.getReturnType()==int.class)return 0;if(m.getReturnType()==boolean.class)return false;return null;});
        try {
            Class<?> unsafe=Class.forName("sun.misc.Unsafe");Field singleton=unsafe.getDeclaredField("theUnsafe");singleton.setAccessible(true);
            CallbackFollower follower=(CallbackFollower)unsafe.getMethod("allocateInstance",Class.class).invoke(singleton.get(null),CallbackFollower.class);
            followerField.set(null,follower);follower.pose=auto.closeFlowerFromHive().getPose(0);
            set(flower,"flowerIntake",servo);set(flower,"position",FlowerIntakeSubsystem2026.Position.UP);
            invoke(auto,"buildPaths");
            PathChain approach=(PathChain)get(auto,"closeFlowerApproachPath");
            check("only close-flower approach gets the lowering callback",approach.getCallbacks().size()==1);
            check("transit has no lowering callback",((PathChain)get(auto,"closeFlowerTransitPath")).getCallbacks().isEmpty());
            var registered=(com.pedropathing.util.FiniteRunAction)approach.getCallbacks().get(0);
            var callback=(com.pedropathing.paths.callbacks.ParametricCallback)get(registered,"callback");
            close("lowering is at 42 percent distance completion",callback.getStartCondition(),.42);
            check("callback belongs to the close approach path",callback.getPathIndex()==0);
            check("building/starting the approach does not lower",writes[0]==0);
            registered.initialize();
            follower.progress=auto.closeFlowerFromHive().getPathCompletion(.4093);check("servo not requested down at turn completion",!registered.isReady());
            follower.progress=.419;check("servo not requested before configured point",!registered.isReady());
            double lo=0,hi=1;
            for(int i=0;i<40;i++){double mid=(lo+hi)/2;if(auto.closeFlowerFromHive().getPathCompletion(mid)<.42)lo=mid;else hi=mid;}
            double lowerT=(lo+hi)/2;
            follower.progress=.42;follower.pose=auto.closeFlowerFromHive().getPose(lowerT);
            check("lowering becomes ready after the planned turn",registered.isReady());
            heading("planned heading is 180 at lowering",auto.closeFlowerFromHive().getHeadingGoal(lowerT),Math.PI);
            double remaining=0;Pose previous=follower.pose;
            for(int i=1;i<=200;i++){Pose current=auto.closeFlowerFromHive().getPoint(lowerT+(1-lowerT)*i/200.);remaining+=current.distanceFrom(previous);previous=current;}
            check("lowering leaves 58 percent of curve length",Math.abs(remaining-.58*auto.closeFlowerFromHive().length())<.25);
            registered.run();registered.run();check("path callback commands the flower down once",writes[0]==1&&FlowerIntakeSubsystem2026.INSTANCE.getPosition()==FlowerIntakeSubsystem2026.Position.DOWN);
            close("testing final-shot cutoff is 28 seconds",FarWithPartnerWithTurret.LATEST_FINAL_CLOSE_SHOT_START_SECONDS,28);
            set(auto,"startPressedNanos",System.nanoTime()-27_500_000_000L);
            check("local final-shot cutoff allows 27.5 seconds",(boolean)invoke(auto,"hasTimeForFinalCloseShot"));
            set(auto,"startPressedNanos",System.nanoTime()-28_100_000_000L);
            check("local final-shot cutoff rejects after 28 seconds",!(boolean)invoke(auto,"hasTimeForFinalCloseShot"));
        } finally {followerField.set(null,previousFollower);set(flower,"flowerIntake",originalServo);set(flower,"position",originalPosition);}
    }
    public static final class CallbackFollower extends com.pedropathing.follower.Follower {
        double progress;Pose pose;
        private CallbackFollower(){super(null,null,null);}
        @Override public com.pedropathing.paths.PathBuilder pathBuilder(){return new com.pedropathing.paths.PathBuilder(this,Constants.pathConstraints);}
        @Override public Pose getPose(){return pose;}
        @Override public double getCurrentTValue(){return progress;}
        @Override public double getPathCompletion(){return progress;}
        @Override public boolean atParametricEnd(){return progress>=.95;}
    }
    private static void set(Object target,String name,Object value)throws Exception {Field f=target.getClass().getDeclaredField(name);f.setAccessible(true);f.set(target,value);}
    private static Command wrapper(Command routine,Supplier<Command> park,BooleanSupplier deadline,Runnable abort)throws Exception {
        Class<?> cls=Class.forName("org.firstinspires.ftc.teamcode.pedroPathing.FarWithPartnerWithTurret$ParkDeadlineCommand");
        Constructor<?> ctor=cls.getDeclaredConstructor(Command.class,Supplier.class,BooleanSupplier.class,Runnable.class);ctor.setAccessible(true);
        return (Command)ctor.newInstance(routine,park,deadline,abort);
    }
    private static void deadlineInterrupt(String phase)throws Exception {
        List<String> events=new ArrayList<>();Probe running=new Probe(phase,events),shot=new Probe("next shot",events),park=new Probe("park",events);
        boolean[] due={false};int[] aborts={0};
        Command cmd=wrapper(new SequentialGroup(running,shot),()->{events.add("capture pose");return park;},()->due[0],()->{aborts[0]++;events.add("cancel outputs");});
        cmd.start();for(int i=0;i<5&&running.starts==0;i++)cmd.update();
        check("phase reached "+phase,running.starts==1);running.done=true;due[0]=true;cmd.update();
        check("deadline interrupts "+phase,running.interrupted&&running.stops==1);
        check("no stale next shot "+phase,shot.starts==0);
        check("abort then capture pose then park "+phase,events.indexOf("cancel outputs")<events.indexOf("capture pose")&&events.indexOf("capture pose")<events.indexOf("start park"));
        check("park started once "+phase,park.starts==1&&aborts[0]==1);
        for(int i=0;i<4;i++)cmd.update();check("deadline remains latched "+phase,park.starts==1&&aborts[0]==1);
        park.done=true;cmd.update();check("park completion "+phase,cmd.isDone()&&park.stops==1&&!park.interrupted);
        cmd.stop(false);check("no double stop "+phase,park.stops==1);
    }
    private static void deadlineAtStart()throws Exception {
        List<String> e=new ArrayList<>();Probe routine=new Probe("routine",e),park=new Probe("park",e);
        Command cmd=wrapper(routine,()->park,()->true,()->e.add("abort"));cmd.start();
        check("expired clock skips routine entirely",routine.starts==0&&park.starts==1);cmd.stop(true);
    }
    private static void normalCompletion()throws Exception {
        List<String> e=new ArrayList<>();Probe routine=new Probe("routine",e);routine.done=true;
        Command cmd=wrapper(routine,()->{throw new AssertionError("unneeded park");},()->false,()->{throw new AssertionError("unneeded abort");});
        cmd.start();cmd.update();check("routine can finish normally",cmd.isDone()&&routine.stops==1&&!routine.interrupted);
    }
    private static void stopDoesNotPark()throws Exception {
        Probe routine=new Probe("routine",new ArrayList<>());
        boolean[] due={false};Command cmd=wrapper(routine,()->{throw new AssertionError("Stop launched park");},()->due[0],()->{throw new AssertionError("Stop triggered deadline");});
        cmd.start();cmd.stop(true);due[0]=true;cmd.update();check("Stop stays stopped",routine.interrupted&&routine.stops==1&&cmd.isDone());
    }
    private static void parkingNotRestarted()throws Exception {
        Probe normalPark=new Probe("normal park",new ArrayList<>());Command cmd=wrapper(normalPark,()->{throw new AssertionError("parking restarted");},()->false,()->{});
        cmd.start();cmd.update();check("normal park keeps control",normalPark.starts==1&&normalPark.stops==0);cmd.stop(true);
    }
    private static final class Probe extends Command {
        final String label;final List<String> events;int starts,stops;boolean done,interrupted;
        Probe(String label,List<String> events){this.label=label;this.events=events;}
        @Override public void start(){starts++;events.add("start "+label);}
        @Override public boolean isDone(){return done;}
        @Override public void stop(boolean interrupted){stops++;this.interrupted=interrupted;events.add("stop "+label);}
    }
    private static void finite(Path p){for(int i=0;i<=50;i++){Pose pos=p.getPoint(i/50.);check("finite on-field path",Double.isFinite(pos.getX())&&Double.isFinite(pos.getY())&&pos.getX()>=0&&pos.getX()<=144&&pos.getY()>=0&&pos.getY()<=144);check("finite heading",Double.isFinite(p.getHeadingGoal(i/50.)));}}
    private static void joined(Path a,Path b){sameLocation("route continuity",a.getPoint(1),b.getPoint(0));heading("heading continuity",a.getHeadingGoal(1),b.getHeadingGoal(0));}
    private static void sameLocation(String label,Pose a,Pose b){close(label+" X",a.getX(),b.getX());close(label+" Y",a.getY(),b.getY());}
    private static void samePath(String label,Path a,Path b){for(int i=0;i<=25;i++){sameLocation(label,a.getPoint(i/25.),b.getPoint(i/25.));heading(label,a.getHeadingGoal(i/25.),b.getHeadingGoal(i/25.));}}
    private static double wrap(double a){return Math.atan2(Math.sin(a),Math.cos(a));}
    private static void heading(String label,double a,double b){close(label,wrap(a-b),0);}
    private static void close(String label,double a,double b){check(label+": "+a+" vs "+b,Math.abs(a-b)<1e-5);}
    private static void check(String label,boolean condition){checks++;if(!condition)throw new AssertionError(label);}
}

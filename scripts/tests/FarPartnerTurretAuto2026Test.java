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
        FarWithPartner old = new FarWithPartner();
        CloseWithPartnerWithTurret close = new CloseWithPartnerWithTurret();
        Path first=auto.farShootingFromStart();
        close("start Y adds exactly one inch",first.getPoint(0).getY(),old.farShootingFromStart().getPoint(0).getY()+1);
        close("start X unchanged",first.getPoint(0).getX(),old.farShootingFromStart().getPoint(0).getX());
        heading("start heading faces the opposite direction",first.getHeadingGoal(0),Math.toRadians(90));
        sameLocation("first shot XY retained",first.getPoint(1),old.farShootingFromStart().getPoint(1));
        heading("first shot rear-facing chassis",first.getHeadingGoal(1),Math.toRadians(125));
        Path[] nominal={first,auto.flowerfar(),auto.flowerRetreat(),auto.throughHive(),auto.gardenFromHive(),
                auto.gardenBackup(),auto.gardenReturn(),auto.closeShoot2(),auto.flowerNearFromClose(),
                auto.closeShoot3FromFlowerNear(),auto.farParkingFromClose(),auto.flowerNearRetreat(),
                auto.farParkingFromFlowerNear(),auto.farParking()};
        for(Path path:nominal) finite(path);
        joined(first,auto.flowerfar());joined(auto.flowerfar(),auto.flowerRetreat());
        joined(auto.flowerRetreat(),auto.throughHive());joined(auto.throughHive(),auto.gardenFromHive());
        joined(auto.gardenFromHive(),auto.gardenBackup());joined(auto.gardenBackup(),auto.gardenReturn());
        joined(auto.gardenReturn(),auto.closeShoot2());joined(auto.closeShoot2(),auto.flowerNearFromClose());
        joined(auto.flowerNearFromClose(),auto.closeShoot3FromFlowerNear());
        joined(auto.closeShoot3FromFlowerNear(),auto.farParkingFromClose());
        joined(auto.flowerNearFromClose(),auto.flowerNearRetreat());
        sameLocation("cleared near flower joins existing parking curve",auto.flowerNearRetreat().getPoint(1),auto.farParkingFromFlowerNear().getPoint(0));
        joined(auto.flowerRetreat(),auto.farParking());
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
        close("retreat X follows revised flower",auto.flowerRetreat().getPoint(1).getX(),46.72);
        Path[] actualApproach=auto.gardenApproachPathsFrom(auto.flowerfar().endPose(),true);
        check("normal approach includes retreat, transit and garden",actualApproach.length==3);
        samePath("runtime retreat matches visualizer",actualApproach[0],auto.flowerRetreat());
        samePath("runtime transit matches visualizer heading edits",actualApproach[1],auto.throughHive());
        samePath("runtime garden matches visualizer",actualApproach[2],auto.gardenFromHive());
        heading("transit rotates by first segment endpoint",auto.throughHive().getHeadingGoal(.1673),Math.toRadians(290));
        heading("transit finishes facing garden",auto.throughHive().getHeadingGoal(.99),Math.toRadians(270));
        for(double t:new double[]{0,.25,.5,.75,1})
            heading("parking uses pasted linear heading",auto.farParkingFromClose().getHeadingGoal(t),Math.toRadians(247+113*t));
        for(Path shot:new Path[]{first,auto.flowerfar(),auto.closeShoot2(),auto.closeShoot3FromFlowerNear()}) {
            Pose p=shot.getPoint(1); double target=Math.atan2(AutonomousShooterRpm2026.shotMapAimY(p)-p.getY(),AutonomousShooterRpm2026.shotMapAimX(p)-p.getX());
            double relative=Math.toDegrees(wrap(target-shot.getHeadingGoal(1)-Math.toRadians(TurretSubsystem2026.ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES)));
            check("goal reachable at every shooting pose",relative>=TurretSubsystem2026.MIN_ANGLE_DEGREES && relative<=TurretSubsystem2026.MAX_ANGLE_DEGREES);
        }
        for(Pose p:new Pose[]{new Pose(46.72,128.8,Math.toRadians(90)),new Pose(14,45.633,Math.PI),
                new Pose(7.5,6.33,Math.toRadians(270)),new Pose(42.924,14.3419,Math.toRadians(247)),
                new Pose(60,78,Math.toRadians(270)),new Pose(63,134,Math.toRadians(90))}) {
            for(boolean down:new boolean[]{false,true}) {
                Path[] park=auto.parkingPathsFrom(p,down);
                sameLocation("deadline park starts at current pose",park[0].getPoint(0),p);
                sameLocation("deadline park reaches far parking box",park[park.length-1].getPoint(1),auto.farParking().getPoint(1));
                if(down) {
                    heading("clear flower before rotating",park[0].getHeadingGoal(1),p.getHeading());
                    close("flower retreat length",park[0].length(),FarWithPartnerWithTurret.FLOWER_RETREAT_INCHES);
                    Pose end=park[0].getPoint(1);
                    close("retreat opposite intake X",end.getX()-p.getX(),-6*Math.cos(p.getHeading()));
                    close("retreat opposite intake Y",end.getY()-p.getY(),-6*Math.sin(p.getHeading()));
                }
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
        Method due=FarWithPartnerWithTurret.class.getDeclaredMethod("shouldStartDeadlinePark",double.class,boolean.class);due.setAccessible(true);
        check("no early abort at 26.99",!(boolean)due.invoke(null,26.99,false));
        check("park at exactly 27",(boolean)due.invoke(null,27.,false));
        check("park after deadline",(boolean)due.invoke(null,29.,false));
        check("do not restart existing park",!(boolean)due.invoke(null,29.,true));
        for(String phase:new String[]{"turret initialization","partner delay","spinup","flower pickup","garden approach","garden backup","garden return","turret aim","feeding"}) deadlineInterrupt(phase);
        deadlineAtStart();normalCompletion();stopDoesNotPark();parkingNotRestarted();
        System.out.println("Passed "+checks+" far-partner turret path/deadline checks.");
    }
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

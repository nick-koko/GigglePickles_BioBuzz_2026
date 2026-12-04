import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.nio.charset.StandardCharsets;
import java.util.*;
import com.google.gson.GsonBuilder;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import dev.nextftc.extensions.pedro.PedroComponent;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.testing.shots.*;
import org.firstinspires.ftc.teamcode.testing.shots.AutonShotSpot2026.Spot;
import org.firstinspires.ftc.teamcode.util.ShotSpotPoseHandoff2026;
import static org.firstinspires.ftc.teamcode.util.ShotSpotPoseHandoff2026.*;

/** Production routes, bounded settling, and measured-pose transfer; no hardware needed. */
public final class ShotSpotMove2026Test {
    private static int checks;
    public static void main(String[] args) throws Exception {
        routes();arrival();handoff();
        if(args.length>0)export(args[0]);
        System.out.println("Passed "+checks+" shooting-spot positioning/handoff checks.");
    }
    private static void routes() {
        check("mover contains a drivetrain follower",new MoveToShootingTestSpotAuto().getComponents().stream().anyMatch(c->c instanceof PedroComponent));
        for(Spot s:ShotSpotMovePlan2026.DESTINATIONS) {
            List<Path> paths=ShotSpotMovePlan2026.route(s);
            check("only expected positioning paths",paths.size()==(s==Spot.OPENING?0:s==Spot.FAR_FLOWER?2:1));
            if(paths.isEmpty())continue;
            samePoint("starts from common physical start",paths.get(0).getPoint(0),ShotSpotMovePlan2026.start());
            sameHeading("starts at 270 degrees",paths.get(0).getHeadingGoal(0),Math.toRadians(270));
            for(int i=0;i<paths.size();i++) {
                Path p=paths.get(i);
                if(i>0) {samePoint("route connection",paths.get(i-1).getPoint(1),p.getPoint(0));
                    sameHeading("heading connection",paths.get(i-1).getHeadingGoal(1),p.getHeadingGoal(0));}
                for(int j=0;j<=100;j++) {
                    Pose at=p.getPoint(j/100.0);
                    check("center path stays within field",at.getX()>=0&&at.getX()<=144&&at.getY()>=0&&at.getY()<=144);
                    if(at.getY()>=52&&at.getY()<=92)check("far route uses left-side corridor",at.getX()>=35&&at.getX()<=40);
                }
            }
            Path last=paths.get(paths.size()-1);Pose target=ShotSpotMovePlan2026.destination(s);
            samePoint("exact shooting endpoint",last.getPoint(1),target);sameHeading("exact shooting heading",last.getHeadingGoal(1),target.getHeading());
        }
        boolean bad=false;try{ShotSpotMovePlan2026.route(Spot.CUSTOM);}catch(IllegalArgumentException e){bad=true;}
        check("unknown custom route is explicit",bad);
    }
    private static ShotSpotArrival2026 gate(Pose p) {return new ShotSpotArrival2026(p,1,3,2,10,.15,12);}
    private static void arrival() {
        Pose p=new Pose(35,120,Math.toRadians(125));var a=gate(p);a.start(1_000_000_000L);
        a.update(2_000_000_000L,new Pose(35,120,Math.toRadians(140)),0,0,true);
        check("position alone cannot finish while still turning",a.state()==ShotSpotArrival2026.State.MOVING);
        a.update(2_100_000_000L,p,5,0,true);
        a.update(2_300_000_000L,p,0,0,true);
        check("speed must settle before dwell starts",a.state()==ShotSpotArrival2026.State.MOVING);
        a.update(2_400_000_000L,p,0,0,false);
        a.update(2_450_000_000L,p,0,0,true);
        a.update(2_550_000_000L,p,0,0,true);
        check("bad localization resets settling window",a.state()==ShotSpotArrival2026.State.MOVING);
        a.update(2_650_000_000L,p,0,0,true);
        check("settled arrival succeeds",a.state()==ShotSpotArrival2026.State.ARRIVED);
        var stuck=gate(p);stuck.start(1_000_000_000L);stuck.update(13_100_000_000L,new Pose(20,40,0),0,0,true);
        check("stuck path times out",stuck.state()==ShotSpotArrival2026.State.TIMED_OUT);
        var noSensor=gate(p);noSensor.start(1_000_000_000L);noSensor.update(13_100_000_000L,null,Double.NaN,Double.NaN,false);
        check("missing runtime pose cannot claim success",noSensor.state()==ShotSpotArrival2026.State.TIMED_OUT);
        check("angle wrapping recognized",gate(new Pose(1,1,Math.toRadians(359))).atTarget(new Pose(1,1,Math.toRadians(1)),0,0));
        boolean bad=false;try{new ShotSpotArrival2026(p,1,3,2,10,.15,Double.POSITIVE_INFINITY);}catch(IllegalArgumentException e){bad=true;}
        check("unbounded timeout rejected",bad);
    }
    private static void handoff() throws Exception {
        Pose ideal=new Pose(35,120,Math.toRadians(125)),actual=new Pose(35.3,119.6,Math.toRadians(127));
        var entry=new ShotSpotPoseHandoff2026("FAR_SHOT",ideal,actual,Source.MOVE_AUTO,Result.ARRIVED,null);
        actual=actual.withX(99);ideal=ideal.withY(99);
        near("handoff owns measured pose",entry.measured().getX(),35.3);
        near("handoff owns requested pose",entry.target().getY(),120);
        Pose copy=entry.measured().withX(88);near("reader's changed pose does not replace handoff",entry.measured().getX(),35.3);
        var op=new AutonShotSpotTest2026();var b=AutonShotSpot2026.defaults(3100,3150,3150);b.selected=Spot.FAR_SHOT;
        set(op,"book",b);set(op,"incoming",entry);choose(op);
        Pose seeded=(Pose)get(op,"declaredPose");
        near("shot test inherits actual X, not waypoint",seeded.getX(),35.3);
        near("shot test inherits actual heading, not waypoint",Math.toDegrees(seeded.getHeading()),127);
        check("successful move needs no manual declaration",!(boolean)get(op,"poseConfirmationRequired"));
        var failed=new ShotSpotPoseHandoff2026("FAR_SHOT",entry.target(),entry.measured(),Source.MOVE_AUTO,Result.TIMED_OUT,null);
        set(op,"incoming",failed);choose(op);
        check("failed mover blocks shooting pose",(boolean)get(op,"poseConfirmationRequired"));
        b.selected=Spot.CLOSE_SHOT;choose(op);
        check("explicit manual selection clears failed pose",!(boolean)get(op,"poseConfirmationRequired")&&get(op,"incoming")==null);
        near("manual selected pose used",((Pose)get(op,"declaredPose")).getX(),Spot.CLOSE_SHOT.x);
        var previous=new ShotSpotPoseHandoff2026("FAR_SHOT",entry.target(),entry.measured(),Source.SHOT_TEST,Result.SAVED_TEST_POSE,null);
        check("previous stationary test can preserve its measured frame",previous.usable());
        boolean bad=false;try{new ShotSpotPoseHandoff2026("FAR_SHOT",entry.target(),null,Source.MOVE_AUTO,Result.ARRIVED,null);}catch(IllegalArgumentException e){bad=true;}
        check("cannot manufacture an arrival pose",bad);
    }
    private static void choose(Object op)throws Exception {Method m=op.getClass().getDeclaredMethod("chooseStartingPose");m.setAccessible(true);m.invoke(op);}
    private static void set(Object op,String field,Object value)throws Exception {Field f=op.getClass().getDeclaredField(field);f.setAccessible(true);f.set(op,value);}
    private static Object get(Object op,String field)throws Exception {Field f=op.getClass().getDeclaredField(field);f.setAccessible(true);return f.get(op);}
    private static Map<String,Object> point(Pose p) {Map<String,Object> m=new LinkedHashMap<>();m.put("x",p.getX());m.put("y",p.getY());return m;}
    private static void export(String output)throws Exception {
        Map<String,Object> data=new LinkedHashMap<>();data.put("start",point(ShotSpotMovePlan2026.start()));
        data.put("startHeading",Math.toDegrees(ShotSpotMovePlan2026.start().getHeading()));List<Object> routes=new ArrayList<>();
        for(Spot s:ShotSpotMovePlan2026.DESTINATIONS) {
            Map<String,Object> r=new LinkedHashMap<>();r.put("spot",s.name());List<Object> paths=new ArrayList<>();List<Path> actual=ShotSpotMovePlan2026.route(s);
            for(int i=0;i<actual.size();i++) {
                Path p=actual.get(i);Map<String,Object> path=new LinkedHashMap<>();List<Object> points=new ArrayList<>();
                for(Pose pos:p.getControlPoints())points.add(point(pos));path.put("points",points);
                double[] breaks=s==Spot.CLOSE_SHOT?new double[]{0,1}:i==0
                        ?new double[]{0,ShotSpotMovePlan2026.FAR_HOLD_END,ShotSpotMovePlan2026.FAR_TURN_END,1}
                        :new double[]{0,ShotSpotMovePlan2026.FLOWER_TURN_END,1};
                List<Object> segments=new ArrayList<>();
                for(int j=1;j<breaks.length;j++) {
                    Map<String,Object> seg=new LinkedHashMap<>();seg.put("startProgress",breaks[j-1]);seg.put("endProgress",breaks[j]);
                    seg.put("startDeg",Math.toDegrees(p.getHeadingGoal(breaks[j-1])));seg.put("endDeg",Math.toDegrees(p.getHeadingGoal(breaks[j])));segments.add(seg);
                }
                path.put("headings",segments);paths.add(path);
            }
            r.put("paths",paths);routes.add(r);
        }
        data.put("routes",routes);Files.write(Paths.get(output),new GsonBuilder().setPrettyPrinting().create().toJson(data).getBytes(StandardCharsets.UTF_8));
    }
    private static void samePoint(String name,Pose a,Pose b){near(name,a.getX(),b.getX());near(name,a.getY(),b.getY());}
    private static void sameHeading(String name,double a,double b){near(name,Math.atan2(Math.sin(a-b),Math.cos(a-b)),0);}
    private static void near(String name,double a,double b){check(name,Math.abs(a-b)<1e-8);}
    private static void check(String name,boolean ok){if(!ok)throw new AssertionError(name);checks++;}
}

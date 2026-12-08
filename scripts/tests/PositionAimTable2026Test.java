import java.lang.reflect.Field;
import java.lang.reflect.Method;
import org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.Point;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import com.pedropathing.geometry.Pose;

/** Position coverage, smooth boundaries, symmetry, and the actual TeleOp selection path. */
public final class PositionAimTable2026Test {
    private static int checks;
    public static void main(String[] args) throws Exception {
        ShotTable.TUNING_MODE=false;ShotTable.TUNING_FOLLOW_CALCULATED=false;
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENFORCE_VISUAL_INTERIOR = false;
        productionAnchors();
        localCorrection();
        invalidConfiguration();
        teleopRouting();
        System.out.println("Passed " + checks + " position-aim checks.");
    }
    private static void productionAnchors() {
        PositionAimTable2026.validateConfiguration();
        check("reviewed production anchors populated", PositionAimTable2026.POINTS.length > 0);
        for (Point p : PositionAimTable2026.POINTS) {
            close("production anchor", p.targetX, ShotTable.lookupAimX(p.robotX, p.foldedY).targetX);
            close("production mirror", p.targetX, ShotTable.lookupAimX(p.robotX, 144-p.foldedY).targetX);
        }
    }
    private static void localCorrection() {
        PositionAimTable2026.ENABLED = true;
        PositionAimTable2026.INFLUENCE_RADIUS_INCHES = 4;
        PositionAimTable2026.POINTS = new Point[]{new Point(10,10,58)};
        close("exact measured target",58,PositionAimTable2026.lookup(10,10,x->60).targetX);
        close("field-half symmetry",58,PositionAimTable2026.lookup(10,134,x->60).targetX);
        close("local taper",58.875,PositionAimTable2026.lookup(10,12,x->60).targetX);
        check("boundary uses baseline",PositionAimTable2026.lookup(10,14,x->60)==null);
        close("continuous at coverage boundary",60,PositionAimTable2026.lookup(10,14-1e-7,x->60).targetX);
        check("same X different Y has no correction",PositionAimTable2026.lookup(10,20,x->60)==null);
        check("unmeasured area has no correction",PositionAimTable2026.lookup(100,10,x->60)==null);
        check("invalid pose has no correction",PositionAimTable2026.lookup(10,Double.NaN,x->60)==null);
        check("outside field has no correction",PositionAimTable2026.lookup(10,145,x->60)==null);
        PositionAimTable2026.POINTS = new Point[]{new Point(10,10,58),new Point(12,10,62)};
        close("anchor not diluted by neighbor",58,PositionAimTable2026.lookup(10,10,x->60).targetX);
        close("symmetric neighbor blend",60,PositionAimTable2026.lookup(11,10,x->60).targetX);
        close("continuous near anchor",58,PositionAimTable2026.lookup(10+1e-7,10,x->60).targetX);
        PositionAimTable2026.POINTS = new Point[0];
        check("empty calibration uses baseline",PositionAimTable2026.lookup(10,10,x->60)==null);
    }
    private static void invalidConfiguration() {
        PositionAimTable2026.POINTS=null;
        rejects("null rows",()->PositionAimTable2026.validateConfiguration());
        PositionAimTable2026.POINTS=new Point[]{new Point(1,10,58),new Point(1,10,59)};
        rejects("duplicate positions",()->PositionAimTable2026.validateConfiguration());
        PositionAimTable2026.POINTS=new Point[]{new Point(2,10,58),new Point(1,10,59)};
        rejects("unsorted positions",()->PositionAimTable2026.validateConfiguration());
        PositionAimTable2026.POINTS=new Point[]{new Point(1,73,58)};
        rejects("unfolded Y",()->PositionAimTable2026.validateConfiguration());
        PositionAimTable2026.POINTS=new Point[]{new Point(1,10,Double.NaN)};
        rejects("invalid target",()->PositionAimTable2026.validateConfiguration());
        PositionAimTable2026.POINTS=new Point[]{new Point(1,10,58)};
        PositionAimTable2026.INFLUENCE_RADIUS_INCHES=0;
        rejects("zero radius",()->PositionAimTable2026.validateConfiguration());
        PositionAimTable2026.INFLUENCE_RADIUS_INCHES=Double.NaN;
        rejects("invalid live radius",()->PositionAimTable2026.lookup(1,10,x->60));
        PositionAimTable2026.ENABLED=false;
        check("disabled correction bypasses unused config",PositionAimTable2026.lookup(1,10,x->60)==null);
        PositionAimTable2026.INFLUENCE_RADIUS_INCHES=4;
    }
    private static void teleopRouting() throws Exception {
        PositionAimTable2026.ENABLED=true;
        PositionAimTable2026.UPPER_RIGHT_AIM_ENABLED=false;
        PositionAimTable2026.NEAR_CORNER_AIM_ENABLED=false;
        PositionAimTable2026.ENFORCE_VISUAL_INTERIOR=false; // Isolate local map routing from optional continuous blend.
        PositionAimTable2026.POINTS=new Point[]{new Point(10,10,58)};
        ShotTable.ENABLED=true;ShotTable.TUNING_MODE=false;
        ShotTable.AIM_POINTS=new ShotTable.AimPoint[]{new ShotTable.AimPoint(0,60),new ShotTable.AimPoint(120,60)};
        ShotTable.SHOTS=new ShotTable.Shot[]{new ShotTable.Shot(0,3000,.4,.5,.3)};
        Method calculate=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);
        calculate.setAccessible(true);
        Object near=calculate.invoke(null,new Pose(10,10,0));
        close("TeleOp position aim",58,number(near,"aimX"));
        close("position does not change distance-derived RPM",ShotTable.lookupDistance(Math.hypot(60-10,60-10)).flywheelRpm,number(near,"baseRpm"));
        Object far=calculate.invoke(null,new Pose(10,134,0));
        close("TeleOp symmetry",58,number(far,"aimX"));
        Object outside=calculate.invoke(null,new Pose(10,30,0));
        close("TeleOp baseline outside local coverage",60,number(outside,"aimX"));
        check("position metadata exposed",ShotTable.lookupAimX(10,10).positionBased);
        close("autonomous single-X API unchanged",60,ShotTable.lookupAimX(10).targetX);
        PositionAimTable2026.ENABLED=false;
        close("off switch restores TeleOp X map",60,number(calculate.invoke(null,new Pose(10,10,0)),"aimX"));
        PositionAimTable2026.ENABLED=true;
        ShotTable.TUNING_MODE=true;ShotTable.TUNING_TARGET_X=55;ShotTable.TUNING_FLYWHEEL_RPM=3100;
        Object manual=calculate.invoke(null,new Pose(10,10,0));
        close("manual aim override wins",55,number(manual,"aimX"));
        close("manual RPM override wins",3100,number(manual,"baseRpm"));
        ShotTable.TUNING_MODE=false;
        PositionAimTable2026.POINTS=null;
        ShotTable.validateMapConfiguration();
        checks++; // Autonomous map validation is independent of TeleOp position calibration.
        rejects("selected TeleOp config fails Init",()->ShotTable.validateConfiguration());
    }
    private static double number(Object o,String name)throws Exception {
        Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);return f.getDouble(o);
    }
    private static void rejects(String label,Runnable action) {
        try {action.run();throw new AssertionError(label+" accepted");}
        catch(IllegalArgumentException expected){checks++;}
    }
    private static void close(String label,double expected,double actual) {
        check(label+": "+expected+" != "+actual,Double.isFinite(actual)&&Math.abs(expected-actual)<1e-6);
    }
    private static void check(String label,boolean ok){checks++;if(!ok)throw new AssertionError(label);}
}

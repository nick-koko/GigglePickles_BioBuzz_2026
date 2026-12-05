import java.lang.reflect.Field;
import java.lang.reflect.Method;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.GlobalRobotData.AutonomousReference;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.util.AutonomousHandoff2026;

/** Actual TeleOp pose-selection path, without robot hardware or Init movement. */
public final class TeleopHandoff2026Test {
    private static int checks;
    private static Method select;
    public static void main(String[] args) throws Exception {
        select=Pickles2026Teleop.class.getDeclaredMethod("selectStartingReference");
        select.setAccessible(true);
        repeatedAndCancelledInit();
        completeSnapshotAndNewerPublication();
        legacyAndInvalidReferences();
        GlobalRobotData.clearAutonomousReference();
        System.out.println("Passed "+checks+" TeleOp handoff lifecycle checks.");
    }

    private static void repeatedAndCancelledInit() throws Exception {
        GlobalRobotData.clearAutonomousReference();
        AutonomousHandoff2026 auto=new AutonomousHandoff2026();
        Pose measured=new Pose(34.60312490388164,120.32058355376476,Math.toRadians(125.44212048505196));
        auto.capture(measured,3,null);
        check("autonomous publishes",auto.publish());
        AutonomousReference ref=GlobalRobotData.peekAutonomousReference();
        Pickles2026Teleop first=new Pickles2026Teleop();select.invoke(first);
        assertPose("first Init uses actual autonomous endpoint",measured,(Pose)get(first,"startingPose"));
        check("first Init preserves publication",GlobalRobotData.peekAutonomousReference()==ref);
        check("ball count retained",ref.ballCount==3);
        // Discard first instance before Play, then initialize another instance.
        Pickles2026Teleop second=new Pickles2026Teleop();select.invoke(second);select.invoke(second);
        assertPose("cancelled/repeated Init retains endpoint",measured,(Pose)get(second,"startingPose"));
        check("all Init reads retain same id",GlobalRobotData.peekAutonomousReference()==ref);
        check("source is autonomous",(boolean)get(second,"startedFromAuton"));
        check("reference is acknowledged after applying Play pose",GlobalRobotData.consumeAutonomousReference(ref));
        check("acknowledgement is single use",!GlobalRobotData.consumeAutonomousReference(ref));
        check("publication consumed",GlobalRobotData.peekAutonomousReference()==null && !GlobalRobotData.hasAutonRun
                && GlobalRobotData.endAutonPose==null && GlobalRobotData.endAutonTurret2026==null);
        Pickles2026Teleop practice=new Pickles2026Teleop();select.invoke(practice);
        check("next practice cannot reuse previous autonomous",!(boolean)get(practice,"startedFromAuton"));
        assertPose("practice uses configured pose",new Pose(Pickles2026Teleop.START_X_INCHES,
                Pickles2026Teleop.START_Y_INCHES,Math.toRadians(Pickles2026Teleop.START_HEADING_DEGREES)),
                (Pose)get(practice,"startingPose"));
    }

    private static void completeSnapshotAndNewerPublication() throws Exception {
        Pose pose=new Pose(35,120,1);
        GlobalRobotData.publishAutonomousReference(pose,4,null);
        AutonomousReference first=GlobalRobotData.peekAutonomousReference();
        check("pose access returns distinct copies",first.pose()!=pose && first.pose()!=first.pose());
        close("publication copies input",35,first.pose().getX());
        close("pose access is immutable",120,first.pose().getY());
        // Legacy fields can no longer erase a complete publication or split its pose/count.
        GlobalRobotData.hasAutonRun=false;GlobalRobotData.endAutonPose=null;GlobalRobotData.endAutonBallCount=-1;
        Pickles2026Teleop tele=new Pickles2026Teleop();select.invoke(tele);
        check("complete reference survives legacy-field clearing",(boolean)get(tele,"startedFromAuton"));
        close("snapshot pose remains authoritative",120,((Pose)get(tele,"startingPose")).getY());
        check("snapshot count remains authoritative",first.ballCount==4);
        GlobalRobotData.publishAutonomousReference(new Pose(40,100,2),2,null);
        AutonomousReference newer=GlobalRobotData.peekAutonomousReference();
        check("new publication has a new identity",newer.id!=first.id);
        check("stale consumer cannot erase a newer run",!GlobalRobotData.consumeAutonomousReference(first)
                && GlobalRobotData.peekAutonomousReference()==newer);
        GlobalRobotData.clearAutonomousReference();
        check("new autonomous Init invalidates previous run",GlobalRobotData.peekAutonomousReference()==null);
    }

    private static void legacyAndInvalidReferences() throws Exception {
        GlobalRobotData.clearAutonomousReference();
        GlobalRobotData.hasAutonRun=true;GlobalRobotData.endAutonPose=new Pose(10,90,0);GlobalRobotData.endAutonBallCount=2;
        AutonomousReference ref=GlobalRobotData.peekAutonomousReference();
        close("legacy producer accepted",90,ref.pose().getY());
        check("legacy publication stable across reads",GlobalRobotData.peekAutonomousReference()==ref);
        check("legacy count accepted",ref.ballCount==2);
        GlobalRobotData.clearAutonomousReference();
        GlobalRobotData.hasAutonRun=true;GlobalRobotData.endAutonPose=null;
        boolean rejected=false;
        try{GlobalRobotData.peekAutonomousReference();}catch(IllegalArgumentException expected){rejected=true;}
        check("invalid claimed handoff cannot silently select practice",rejected);
        GlobalRobotData.clearAutonomousReference();
        check("no handoff is legitimate fresh practice",GlobalRobotData.peekAutonomousReference()==null);
    }
    private static Object get(Object o,String name)throws Exception {
        Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);return f.get(o);
    }
    private static void assertPose(String label,Pose a,Pose b){
        close(label+" X",a.getX(),b.getX());close(label+" Y",a.getY(),b.getY());close(label+" heading",a.getHeading(),b.getHeading());
    }
    private static void close(String label,double a,double b){check(label,Math.abs(a-b)<1e-9);}
    private static void check(String label,boolean ok){checks++;if(!ok)throw new AssertionError(label);}
}

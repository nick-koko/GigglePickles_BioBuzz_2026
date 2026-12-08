import java.lang.reflect.*;
import java.io.File;
import java.nio.file.Files;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.logging.ShotTuningRecorder2026;

public final class TuningFollow2026Test {
    private static int checks;
    private static Method calculate;
    public static void main(String[] args)throws Exception {
        check("normal practice default, calculated-follow tuning available",!ShotTable.TUNING_MODE&&ShotTable.TUNING_FOLLOW_CALCULATED);
        calculate=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);calculate.setAccessible(true);
        ShotTable.TUNING_MODE=false;
        Object automatic=shot(88,136);
        ShotTable.TUNING_MODE=true;ShotTable.resetTuningOverrides();
        Object initial=shot(88,136);
        for(String field:new String[]{"rpm","aimX","aimY"})close("initial uses actual automatic "+field,value(automatic,field),value(initial,field));
        close("Panels publishes automatic RPM",value(automatic,"rpm"),ShotTable.TUNING_FLYWHEEL_RPM);
        close("Panels publishes final Y",value(automatic,"aimY"),ShotTable.TUNING_TARGET_Y);
        ShotTable.TUNING_TARGET_X+=1.5;ShotTable.TUNING_FLYWHEEL_RPM+=33;
        Object edited=shot(88,136);
        close("edited X exact after all map corrections",value(automatic,"aimX")+1.5,value(edited,"aimX"));
        close("edited RPM exact",value(automatic,"rpm")+33,value(edited,"rpm"));
        double pinnedX=value(edited,"aimX"),pinnedRpm=value(edited,"rpm");
        Object moved=shot(35,30);
        close("edited X stays pinned at another pose",pinnedX,value(moved,"aimX"));
        close("edited RPM stays pinned at another pose",pinnedRpm,value(moved,"rpm"));
        close("unedited Y follows field half",58.5,value(moved,"aimY"));
        ShotTable.TUNING_TARGET_Y=Double.NaN;
        boolean invalidY=false;
        try{shot(35,30);}catch(InvocationTargetException expectedInvalid){invalidY=expectedInvalid.getCause() instanceof IllegalArgumentException;}
        check("invalid tuning Y rejected",invalidY);
        ShotTable.TUNING_TARGET_Y=59.25;shot(35,30);
        close("Y independently pins",59.25,value(shot(35,130),"aimY"));
        ShotTable.TUNING_FEEDER_POWER=.32;shot(35,130);
        check("status identifies edited feeder",ShotTable.tuningOverrideStatus().contains("FEEDER"));
        ShotTable.TUNING_RESET_REQUEST_ID++;
        Object reset=shot(35,130);
        check("reset releases every override",ShotTable.tuningOverrideStatus().startsWith("NONE"));
        ShotTable.TUNING_MODE=false;Object expected=shot(35,130);ShotTable.TUNING_MODE=true;
        Object follow=shot(35,130);
        for(String field:new String[]{"rpm","aimX","aimY"})close("reset follows "+field,value(expected,field),value(follow,field));
        ShotTable.setTuningVolleyActive(true);
        Object held=shot(88,136);
        for(String field:new String[]{"rpm","aimX","aimY"})close("automatic inputs held during volley "+field,value(follow,field),value(held,field));
        ShotTable.TUNING_TARGET_X=value(held,"aimX")+.5;
        close("explicit edit during volley still takes effect",value(held,"aimX")+.5,value(shot(88,136),"aimX"));
        ShotTable.setTuningVolleyActive(false);
        File directory=Files.createTempDirectory("tuning-follow-").toFile();
        ShotTuningRecorder2026 recorder=new ShotTuningRecorder2026(directory);
        recorder.resetCaptureInputs(false,0);
        recorder.stage(new ShotTuningRecorder2026.Sample(1,1,88,136,0,70,55,86,3300,.4,.4,.3,3280,13,4,1,.05));
        Method keep=Pickles2026Teleop.class.getDeclaredMethod("keepTuningVolley",ShotTuningRecorder2026.class);keep.setAccessible(true);
        check("unfinished capture rejected",keep.invoke(null,recorder)==null);
        check("rejected capture keeps edits",ShotTable.tuningOverrideStatus().contains("X"));
        recorder.finishVolley(1,"FEED_TIMER_COMPLETE");
        check("completed capture accepted",keep.invoke(null,recorder)!=null);
        check("accepted capture releases edits",ShotTable.tuningOverrideStatus().startsWith("NONE"));
        Object afterKeep=shot(88,136);
        ShotTable.TUNING_MODE=false;Object expectedAfterKeep=shot(88,136);
        for(String field:new String[]{"rpm","aimX","aimY"})close("capture resumes live "+field,value(expectedAfterKeep,field),value(afterKeep,field));
        recorder.close();check("writer terminates",recorder.awaitClosed(3000));
        check("capture exported",recorder.getExportedCount()==1&&new File(directory,"samples.csv").isFile());
        String csv=new String(Files.readAllBytes(new File(directory,"samples.csv").toPath()),java.nio.charset.StandardCharsets.UTF_8);
        check("capture includes final target Y",csv.contains("target_y_in")&&csv.contains("86.0"));
        for(File file:directory.listFiles())file.delete();directory.delete();
        System.out.println("Passed "+checks+" live tuning checks.");
    }
    private static Object shot(double x,double y)throws Exception{return calculate.invoke(null,new Pose(x,y,0));}
    private static double value(Object o,String name)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);return f.getDouble(o);}
    private static void close(String name,double expected,double actual){check(name,Math.abs(expected-actual)<1e-8);}
    private static void check(String name,boolean result){checks++;if(!result)throw new AssertionError(name);}
}

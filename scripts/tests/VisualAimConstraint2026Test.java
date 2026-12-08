import java.lang.reflect.Field;
import java.lang.reflect.Method;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ConstrainedTarget;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;

/** Continuous experiment: includes gaps, interpolation, both halves and direct-slice fallback. */
public final class VisualAimConstraint2026Test {
    private static int checks;
    public static void main(String[] args) throws Exception {
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.UPPER_WALL_LEFT_AIM_ENABLED=false;
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.LOWER_WALL_RIGHT_AIM_ENABLED=false;
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.UPPER_CORNER_AIM_ENABLED=false;
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.LOWER_CORNER_AIM_ENABLED=false;
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.FIELD_AIM_TRIMS_ENABLED=false;
        ShotTable.TUNING_MODE=false;ShotTable.TUNING_FOLLOW_CALCULATED=false;
        for(double[] pose:new double[][]{{10.6,5.4},{10.6,138.6},{24,24},{27,5.4},{30,5.4}}){
            PositionAimTable2026.NEAR_CORNER_AIM_ENABLED=false;
            ConstrainedTarget before=PositionAimTable2026.constrainTarget(pose[0],pose[1],58,pose[1]>72?84:60);
            PositionAimTable2026.NEAR_CORNER_AIM_ENABLED=true;
            ConstrainedTarget after=PositionAimTable2026.constrainTarget(pose[0],pose[1],58,pose[1]>72?84:60);
            double expected=pose[0]==27?.75:pose[0]==30?0:1.5;
            close("corner final X offset",expected,after.targetX-before.targetX);
            close("corner retains target Y",before.targetY,after.targetY);
        }
        Method cornerCalculate=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);
        cornerCalculate.setAccessible(true);
        for(double y:new double[]{5.4,138.6}) {
            PositionAimTable2026.NEAR_CORNER_AIM_ENABLED=false;
            Object before=cornerCalculate.invoke(null,new Pose(10.6,y,0));
            PositionAimTable2026.NEAR_CORNER_AIM_ENABLED=true;
            Object after=cornerCalculate.invoke(null,new Pose(10.6,y,0));
            close("TeleOp applies final corner X correction",1.5,value(after,"aimX")-value(before,"aimX"));
            close("TeleOp corner keeps RPM",value(before,"rpm"),value(after,"rpm"));
            close("TeleOp corner keeps Y",value(before,"aimY"),value(after,"aimY"));
        }
        for(double[] pose:new double[][]{{88.0055,136.3292,4.5},{110,136,4.5},{72,120,4.5},{120,144,4.5},{69,130,2.25},{123,130,2.25},{90,117,2.25},{66,130,0},{126,130,0},{90,114,0},{90,8,0}}){
            PositionAimTable2026.UPPER_RIGHT_AIM_ENABLED=false;
            Object before=cornerCalculate.invoke(null,new Pose(pose[0],pose[1],0));
            PositionAimTable2026.UPPER_RIGHT_AIM_ENABLED=true;
            Object after=cornerCalculate.invoke(null,new Pose(pose[0],pose[1],0));
            close("upper region final X correction",pose[2],value(after,"aimX")-value(before,"aimX"));
            close("upper region keeps RPM",value(before,"rpm"),value(after,"rpm"));
            close("upper region keeps Y",value(before,"aimY"),value(after,"aimY"));
        }
        PositionAimTable2026.UPPER_RIGHT_AIM_ENABLED=false;
        PositionAimTable2026.NEAR_CORNER_AIM_ENABLED=false; // Remaining checks isolate the picture blend.
        check("continuous picture blend defaults enabled",PositionAimTable2026.ENFORCE_VISUAL_INTERIOR);
        close("quarter-picture blend default",.25,PositionAimTable2026.VISUAL_TARGET_BLEND);
        Method baselineCalculate=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);
        baselineCalculate.setAccessible(true);
        for(double[] pose:new double[][]{{84.1117,134.8989},{112.0902,129.8062},{5.3815,133.9876},{84.1117,9.1011}}){
            double preferredX=ShotTable.lookupAimX(pose[0],pose[1]).targetX,preferredY=pose[1]>72?84:60;
            PositionAimTable2026.VISUAL_TARGET_BLEND=1;
            ConstrainedTarget full=PositionAimTable2026.constrainTarget(pose[0],pose[1],preferredX,preferredY);
            PositionAimTable2026.VISUAL_TARGET_BLEND=.25;
            Object actual=baselineCalculate.invoke(null,new Pose(pose[0],pose[1],0));
            close("integrated 75/25 X",.75*preferredX+.25*full.targetX,value(actual,"aimX"));
            close("integrated 75/25 Y",pose[1]>72?86:58.5,value(actual,"aimY"));
            close("helper 75/25 Y",.75*preferredY+.25*full.targetY,value(actual,"aimY"));
        }
        PositionAimTable2026.VISUAL_TARGET_BLEND=0;
        ConstrainedTarget zero=PositionAimTable2026.constrainTarget(112,130,58,84);
        close("zero blend X",58,zero.targetX);close("zero blend Y",84,zero.targetY);
        PositionAimTable2026.VISUAL_TARGET_BLEND=Double.NaN;
        boolean blendRejected=false;
        try{PositionAimTable2026.validateConfiguration();}catch(IllegalArgumentException expected){blendRejected=true;}
        check("invalid blend rejected",blendRejected);
        PositionAimTable2026.VISUAL_TARGET_BLEND=1;
        ConstrainedTarget left=PositionAimTable2026.constrainTarget(5.3815,133.9876,59.758408952,84);
        check("left-side approach aims across to right interior",left.targetX>61.9&&left.targetX<62&&left.targetY==92&&left.reason.equals("FAR_SIDE"));
        ConstrainedTarget right=PositionAimTable2026.constrainTarget(112.0902,129.8062,52.6122,84);
        check("right-side approach aims across to left interior",right.targetX>53&&right.targetX<53.1&&right.targetY==92);
        ConstrainedTarget centerLeft=PositionAimTable2026.constrainTarget(57.49,20,57.5,60);
        ConstrainedTarget centerRight=PositionAimTable2026.constrainTarget(57.51,20,57.5,60);
        check("center transition is smooth",Math.abs(centerLeft.targetX-centerRight.targetX)<.01);
        PositionAimTable2026.VISUAL_AIM_FOR_FAR_SIDE=false;
        ConstrainedTarget gap=PositionAimTable2026.constrainTarget(116,102,57,84);
        close("unrecorded gap corrected",20.6,gap.targetX);
        check("normal correction retains reference Y",gap.targetY==84 && gap.reason.equals("CLAMP_X"));
        ConstrainedTarget wrong=PositionAimTable2026.constrainTarget(116,58,57,60);
        check("wrong-facing reference uses guide directly",wrong.reason.equals("DIRECT_SLICE") && wrong.targetY==54);
        PositionAimTable2026.VISUAL_AIM_FOR_FAR_SIDE=true;
        for(int x=0;x<=144;x+=2)for(int y=0;y<=144;y+=2){
            double preferred=ShotTable.lookupAimX(x,y).targetX;
            ConstrainedTarget target=PositionAimTable2026.constrainTarget(x,y,preferred,y>72?84:60);
            check("finite field target",Double.isFinite(target.targetX)&&Double.isFinite(target.targetY)
                    && target.targetX>=0&&target.targetX<=144);
            double plane=y>72?92:54,cross;
            if(Math.abs(target.targetY-plane)<1e-9)cross=target.targetX;
            else {
                double fraction=(plane-y)/(target.targetY-y);
                check("guide is forward",Double.isFinite(fraction)&&fraction>0);
                cross=x+(target.targetX-x)*fraction;
            }
            check("all field positions meet picture corridor",cross>=52-1e-8&&cross<=63+1e-8);
        }
        Method calculate=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);
        calculate.setAccessible(true);
        Object shot=calculate.invoke(null,new Pose(116,102,0));
        check("actual TeleOp uses far-side policy",value(shot,"aimX")>53&&value(shot,"aimX")<53.1&&value(shot,"aimY")==92);
        close("actual TeleOp preserves nominal RPM",ShotTable.lookupDistance(Math.hypot(60-116,84-102)).flywheelRpm,value(shot,"rpm"));
        close("autonomous X-only lookup unchanged",57,ShotTable.lookupAimX(116).targetX);
        ShotTable.TUNING_MODE=true;
        Object manual=calculate.invoke(null,new Pose(116,102,0));
        close("manual tuning remains exact",ShotTable.TUNING_TARGET_X,value(manual,"aimX"));
        ShotTable.TUNING_MODE=false;
        PositionAimTable2026.ENFORCE_VISUAL_INTERIOR=false;
        ConstrainedTarget disabled=PositionAimTable2026.constrainTarget(116,102,57,84);
        check("rollback restores original target",disabled.targetX==57&&disabled.targetY==84);
        PositionAimTable2026.ENFORCE_VISUAL_INTERIOR=true;
        ConstrainedTarget unknown=PositionAimTable2026.constrainTarget(Double.NaN,102,57,84);
        check("invalid pose has no fabricated target",Double.isNaN(unknown.targetX)&&Double.isNaN(unknown.targetY));
        PositionAimTable2026.VISUAL_INTERIOR_MIN_X=Double.NaN;
        boolean rejected=false;
        try{PositionAimTable2026.validateConfiguration();}catch(IllegalArgumentException expected){rejected=true;}
        check("invalid guide fails Init validation",rejected);
        PositionAimTable2026.VISUAL_INTERIOR_MIN_X=52;
        System.out.println("Passed "+checks+" continuous visual-aim checks.");
    }
    private static double value(Object o,String name)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);return f.getDouble(o);}
    private static void close(String label,double a,double b){check(label,Math.abs(a-b)<1e-7);}
    private static void check(String label,boolean ok){checks++;if(!ok)throw new AssertionError(label);}
}

import java.lang.reflect.*;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026;
public final class LowerWallAim2026Test {
 static int checks;static Method calculate;
 public static void main(String[] args)throws Exception {
  calculate=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);calculate.setAccessible(true);
  check("new lower-wall correction defaults on",PositionAimTable2026.LOWER_WALL_RIGHT_AIM_ENABLED);
  for(double[] p:new double[][]{{77.45,12.5575,5},{92,12,5},{120,20,5},{144,24,5},{74.45,12,2.5},{85,27,2.5},{71.45,12,0},{85,30,0},{77.45,131.4425,0},{85,135,0},{10.3387,133.0183,0},{50,12,0}}){
   PositionAimTable2026.LOWER_WALL_RIGHT_AIM_ENABLED=false;Object before=shot(p[0],p[1]);
   PositionAimTable2026.LOWER_WALL_RIGHT_AIM_ENABLED=true;Object after=shot(p[0],p[1]);
   close("final X correction",p[2],value(after,"aimX")-value(before,"aimX"));
   close("Y preserved",value(before,"aimY"),value(after,"aimY"));
   close("RPM preserved",value(before,"rpm"),value(after,"rpm"));
  }
  PositionAimTable2026.LOWER_WALL_RIGHT_AIM_X_OFFSET=Double.NaN;boolean rejected=false;
  try{PositionAimTable2026.validateConfiguration();}catch(IllegalArgumentException e){rejected=true;}
  check("invalid correction rejected",rejected);PositionAimTable2026.LOWER_WALL_RIGHT_AIM_X_OFFSET=5;
  System.out.println("Passed "+checks+" lower-wall and upper-side isolation checks.");
 }
 static Object shot(double x,double y)throws Exception{return calculate.invoke(null,new Pose(x,y,0));}
 static double value(Object o,String name)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);return f.getDouble(o);}
 static void close(String name,double a,double b){check(name,Math.abs(a-b)<1e-7);}
 static void check(String name,boolean ok){checks++;if(!ok)throw new AssertionError(name);}
}

import java.lang.reflect.*;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
public final class SideRpmCurves2026Test {
 static int checks;
 public static void main(String[] args)throws Exception {
  check("independent curves enabled",ShotTable.ENABLE_SIDE_RPM_CURVES);
  ShotTable.validateConfiguration();
  for(double d=20;d<=100;d+=.125) {
   double legacy=ShotTable.lookupDistance(d).flywheelRpm;
   close("upper unchanged",legacy,ShotTable.lookupDistance(d,134).flywheelRpm);
   double change=-20*Math.max(0,Math.min(1,Math.min((d-55)/2,(63-d)/2)));
   close("only lower trial changes",legacy+change,ShotTable.lookupDistance(d,10).flywheelRpm);
   close("shared feeding unchanged",ShotTable.lookupDistance(d).feederPower,ShotTable.lookupDistance(d,10).feederPower);
  }
  close("full lower correction",ShotTable.lookupDistance(58,134).flywheelRpm-20,ShotTable.lookupDistance(58,10).flywheelRpm);
  close("fade shoulder",ShotTable.lookupDistance(56,134).flywheelRpm-10,ShotTable.lookupDistance(56,10).flywheelRpm);
  ShotTable.RpmPoint[] upper=ShotTable.UPPER_RPM_POINTS,lower=ShotTable.LOWER_RPM_POINTS;
  ShotTable.LOWER_RPM_POINTS=new ShotTable.RpmPoint[]{new ShotTable.RpmPoint(0,2000)};
  close("lower edit leaves upper alone",ShotTable.lookupDistance(58).flywheelRpm,ShotTable.lookupDistance(58,134).flywheelRpm);
  close("new lower selected",2000,ShotTable.lookupDistance(58,10).flywheelRpm);
  ShotTable.UPPER_RPM_POINTS=new ShotTable.RpmPoint[]{new ShotTable.RpmPoint(0,3500)};
  close("upper edit leaves lower alone",2000,ShotTable.lookupDistance(58,10).flywheelRpm);
  close("split boundary selects lower",2000,ShotTable.lookupDistance(58,72).flywheelRpm);
  close("above split selects upper",3500,ShotTable.lookupDistance(58,72.001).flywheelRpm);
  Method calc=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);calc.setAccessible(true);
  Object below=calc.invoke(null,new Pose(60,10,0)),above=calc.invoke(null,new Pose(60,134,0));
  close("actual TeleOp selects lower",2000,value(below,"rpm"));
  close("actual TeleOp selects upper",3500,value(above,"rpm"));
  Method move=Pickles2026Teleop.class.getDeclaredMethod("calculateMovingRpmCompensation",Pose.class,below.getClass(),double.class,double.class);move.setAccessible(true);
  Pickles2026Teleop.ENABLE_MOVING_SHOT_COMPENSATION=true;
  close("moving compensation does not undo side curve",0,(Double)move.invoke(null,new Pose(60,10,0),below,0.0,0.0));
  ShotTable.ENABLE_SIDE_RPM_CURVES=false;
  close("disable returns shared curve",ShotTable.lookupDistance(58).flywheelRpm,ShotTable.lookupDistance(58,10).flywheelRpm);
  ShotTable.ENABLE_SIDE_RPM_CURVES=true;ShotTable.UPPER_RPM_POINTS=upper;ShotTable.LOWER_RPM_POINTS=lower;
  ShotTable.LOWER_RPM_POINTS=null;boolean bad=false;try{ShotTable.validateConfiguration();}catch(IllegalArgumentException ex){bad=true;}
  check("Init rejects missing selected curve",bad);ShotTable.LOWER_RPM_POINTS=lower;
  check("invalid Y does not pick a side",ShotTable.lookupDistance(58,Double.NaN)==null);
  System.out.println("Passed "+checks+" side RPM curve checks.");
 }
 static double value(Object o,String n)throws Exception{Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);return f.getDouble(o);}
 static void close(String n,double a,double b){check(n,Math.abs(a-b)<1e-7);}
 static void check(String n,boolean ok){checks++;if(!ok)throw new AssertionError(n);}
}

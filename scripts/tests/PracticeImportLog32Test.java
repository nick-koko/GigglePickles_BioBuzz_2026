import java.lang.reflect.*;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
public final class PracticeImportLog32Test {
 static int checks;static Method calc;
 public static void main(String[] args)throws Exception {
  calc=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);calc.setAccessible(true);
  PositionAimTable2026.FIELD_AIM_TRIMS_ENABLED=false;
  Object old17=shot(100.94709261195867,131.49669737327756),old13=shot(101.71160840612697,131.07483390748033);
  PositionAimTable2026.FIELD_AIM_TRIMS_ENABLED=true;
  Object new17=shot(100.94709261195867,131.49669737327756),new13=shot(101.71160840612697,131.07483390748033);
  close("approved log33 volley17 moves finalX left2",-2,value(new17,"aimX")-value(old17,"aimX"));
  close("nearby volley13 receives local taper",-1.6754858656099996,value(new13,"aimX")-value(old13,"aimX"));
  close("log33 aim edit preserves RPM",value(old17,"rpm"),value(new17,"rpm"));
  close("log33 aim edit preserves Y",value(old17,"aimY"),value(new17,"aimY"));
  close("log33 aim edit does not mirror",0,PositionAimTable2026.fieldAimTrimX(100.94709261195867,12.503302626722444));
  check("normal tuning mode",!ShotTable.TUNING_MODE);
  check("one-ball bonus reduced to75",ShotTable.SINGLE_BALL_RPM_BONUS==75);
  double[][] p={
{61.824859859436515,133.29257274237204,56.59107905287058},
{59.56032580278051,10.971290408156989,56.87448463438811},
{41.48159237358514,127.16193251722441,59.46832884303541},
};
  for(double[] z:p){
   PositionAimTable2026.FIELD_AIM_TRIMS_ENABLED=false;Object before=shot(z[0],z[1]);
   PositionAimTable2026.FIELD_AIM_TRIMS_ENABLED=true;Object after=shot(z[0],z[1]);
   close("final fieldX adjustment",-2,value(after,"aimX")-value(before,"aimX"));
   close("correct final target",z[2],value(after,"aimX"));
   close("preserve final Y",value(before,"aimY"),value(after,"aimY"));
   close("preserve RPM",value(before,"rpm"),value(after,"rpm"));
  }
  close("volley18 RPM plus33",3014.039847495,value(shot(56.35157787893701,12.91562658595288),"rpm"));
  close("four-inch fade boundary",0,PositionAimTable2026.fieldAimTrimX(45.48159237358514,127.16193251722441));
  close("physical fieldY is not mirrored",0,PositionAimTable2026.fieldAimTrimX(41.48159237358514,16.838067482775585));
  close("volley4 localRPM plus33",3014.039847495,value(shot(60.4657607191191,129.0197081077756),"rpm"));
  close("one-ball high-shot location gets no neighboring RPM correction",0,ShotTable.lookupPositionRpmTrim(69.089,128.067));
  close("RPM corrections do not mirror",0,ShotTable.lookupPositionRpmTrim(56.35157787893701,131.08437341404712));
  ShotTable.PositionRpmTrim[] savedRpm=ShotTable.POSITION_RPM_TRIMS;
  ShotTable.POSITION_RPM_TRIMS=null;boolean invalidRpm=false;
  try{ShotTable.validateConfiguration();}catch(IllegalArgumentException ex){invalidRpm=true;}
  check("invalid localRPM array rejected",invalidRpm);ShotTable.POSITION_RPM_TRIMS=savedRpm;
  PositionAimTable2026.FieldAimTrim[] saved=PositionAimTable2026.FIELD_AIM_TRIMS;
  PositionAimTable2026.FIELD_AIM_TRIMS=null;boolean rejected=false;
  try{PositionAimTable2026.validateConfiguration();}catch(IllegalArgumentException e){rejected=true;}
  check("invalid required array rejected",rejected);PositionAimTable2026.FIELD_AIM_TRIMS=saved;
  System.out.println("Passed "+checks+" log32 map import checks.");
 }
 static Object shot(double x,double y)throws Exception{return calc.invoke(null,new Pose(x,y,0));}
 static double value(Object o,String name)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);return f.getDouble(o);}
 static void close(String name,double a,double b){check(name,Math.abs(a-b)<1e-7);}
 static void check(String name,boolean ok){checks++;if(!ok)throw new AssertionError(name);}
}

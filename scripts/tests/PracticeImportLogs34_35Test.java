import java.lang.reflect.*;
import java.util.Arrays;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026;
public final class PracticeImportLogs34_35Test {
 static int checks;static Method calc;
 public static void main(String[] args)throws Exception {
  calc=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);calc.setAccessible(true);
  PositionAimTable2026.FieldAimTrim[] allAim=PositionAimTable2026.FIELD_AIM_TRIMS;
  PositionAimTable2026.FieldAimTrim[] oldAim=Arrays.copyOfRange(allAim,13,allAim.length);
  ShotTable.PositionRpmTrim[] allRPM=ShotTable.POSITION_RPM_TRIMS;
  ShotTable.PositionRpmTrim[] oldRPM=Arrays.copyOfRange(allRPM,7,allRPM.length);
  for(int i=0;i<13;i++) {
   PositionAimTable2026.FieldAimTrim p=allAim[i];
   PositionAimTable2026.FIELD_AIM_TRIMS=oldAim;Object before=shot(p.robotX,p.robotY);
   PositionAimTable2026.FIELD_AIM_TRIMS=allAim;Object after=shot(p.robotX,p.robotY);
   close("exact approved finalX correction",p.deltaX,v(after,"aimX")-v(before,"aimX"));
   close("aim correction preserves RPM",v(before,"rpm"),v(after,"rpm"));
   close("aim correction preserves finalY",v(before,"aimY"),v(after,"aimY"));
   PositionAimTable2026.FIELD_AIM_TRIMS=oldAim;double oldMirror=PositionAimTable2026.fieldAimTrimX(p.robotX,144-p.robotY);
   PositionAimTable2026.FIELD_AIM_TRIMS=allAim;
   close("aim corrections do not mirror",oldMirror,PositionAimTable2026.fieldAimTrimX(p.robotX,144-p.robotY));
  }
  for(int i=0;i<7;i++) {
   ShotTable.PositionRpmTrim p=allRPM[i];
   ShotTable.POSITION_RPM_TRIMS=oldRPM;Object before=shot(p.robotX,p.robotY);
   ShotTable.POSITION_RPM_TRIMS=allRPM;Object after=shot(p.robotX,p.robotY);
   close("exact approved RPM correction",p.deltaRpm,v(after,"rpm")-v(before,"rpm"));
   close("RPM correction preserves aim",v(before,"aimX"),v(after,"aimX"));
   ShotTable.POSITION_RPM_TRIMS=oldRPM;double oldMirror=ShotTable.lookupPositionRpmTrim(p.robotX,144-p.robotY);
   ShotTable.POSITION_RPM_TRIMS=allRPM;
   close("RPM corrections do not mirror",oldMirror,ShotTable.lookupPositionRpmTrim(p.robotX,144-p.robotY));
  }
  // Successful latest points must retain the old tested local contribution exactly.
  for(int i=17;i<allAim.length;i++) {
   PositionAimTable2026.FieldAimTrim p=allAim[i];
   PositionAimTable2026.FIELD_AIM_TRIMS=Arrays.copyOfRange(allAim,13,17);
   double before=v(shot(p.robotX,p.robotY),"aimX");
   PositionAimTable2026.FIELD_AIM_TRIMS=allAim;
   close("successful aim protected",before,v(shot(p.robotX,p.robotY),"aimX"));
  }
  for(int i=9;i<allRPM.length;i++) {
   ShotTable.PositionRpmTrim p=allRPM[i];
   ShotTable.POSITION_RPM_TRIMS=Arrays.copyOfRange(allRPM,7,9);
   double before=v(shot(p.robotX,p.robotY),"rpm");
   ShotTable.POSITION_RPM_TRIMS=allRPM;
   close("successful RPM protected",before,v(shot(p.robotX,p.robotY),"rpm"));
  }
  PositionAimTable2026.FIELD_AIM_TRIMS=new PositionAimTable2026.FieldAimTrim[]{
    new PositionAimTable2026.FieldAimTrim(10,10,10,3,4),new PositionAimTable2026.FieldAimTrim(12,10,0,3,1)};
  close("higher confidence influences between anchors",(64.0/81)*8,PositionAimTable2026.fieldAimTrimX(11,10));
  close("measured center remains exact",10,PositionAimTable2026.fieldAimTrimX(10,10));
  PositionAimTable2026.FIELD_AIM_TRIMS=allAim;
  // User requested preserving the lower11/12/15 orientation-review neighborhood.
  for(double[] p:new double[][]{{91.54,17.58},{91.92,17.59},{90.01,17.90}}) {
   PositionAimTable2026.FIELD_AIM_TRIMS=oldAim;double before=v(shot(p[0],p[1]),"aimX");
   PositionAimTable2026.FIELD_AIM_TRIMS=allAim;
   close("held neighborhood unchanged",before,v(shot(p[0],p[1]),"aimX"));
  }
  System.out.println("Passed "+checks+" log34/35 calibration checks.");
 }
 static Object shot(double x,double y)throws Exception{return calc.invoke(null,new Pose(x,y,0));}
 static double v(Object o,String n)throws Exception{Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);return f.getDouble(o);}
 static void close(String n,double a,double b){checks++;if(Math.abs(a-b)>1e-7)throw new AssertionError(n+": "+a+" vs "+b);}
}

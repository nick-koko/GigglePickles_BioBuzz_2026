import java.lang.reflect.*;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.IntakeWithSensorsSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
public final class SingleBallAndWall2026Test {
 static int checks;static Method calculate;
 public static void main(String[] args)throws Exception {
  calculate=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);calculate.setAccessible(true);
  check("normal tuning remains off",!ShotTable.TUNING_MODE);
  for(double[] p:new double[][]{{54.178,8.75},{85,135},{10.3387,133.0183}}){
   count(0);Object baseline=shot(p[0],p[1]);
   count(1);Object one=shot(p[0],p[1]);
   close("one ball adds exactly75RPM",75,value(one,"rpm")-value(baseline,"rpm"));
   close("one-ball RPM cannot alter aim",value(baseline,"aimX"),value(one,"aimX"));
   for(int c:new int[]{2,3,4}){count(c);close("multi-ball RPM unchanged",value(baseline,"rpm"),value(shot(p[0],p[1]),"rpm"));}
  }
  Method motion=Pickles2026Teleop.class.getDeclaredMethod("calculateMovingRpmCompensation",Pose.class,calculate.getReturnType(),double.class,double.class);motion.setAccessible(true);
  Pickles2026Teleop.ENABLE_MOVING_SHOT_COMPENSATION=true;
  count(0);Object multi=shot(85,135);count(1);Object single=shot(85,135);
  close("stationary compensation cannot subtract single bonus",0,(double)motion.invoke(null,new Pose(85,135,0),single,0.,0.));
  close("moving compensation retains additive single bonus",(double)motion.invoke(null,new Pose(85,135,0),multi,0.,5.),(double)motion.invoke(null,new Pose(85,135,0),single,0.,5.));
  count(1);ShotTable.TUNING_MODE=true;ShotTable.resetTuningOverrides();Object live=shot(85,135);
  ShotTable.TUNING_FLYWHEEL_RPM=3200;close("explicit tuning RPM is final, no extra75",3200,value(shot(85,135),"rpm"));
  ShotTable.TUNING_MODE=false;ShotTable.resetTuningOverrides();
  Pickles2026Teleop teleop=new Pickles2026Teleop();
  Field sf=Pickles2026Teleop.class.getDeclaredField("shotSequence");sf.setAccessible(true);Object seq=sf.get(teleop);
  Method held=Pickles2026Teleop.class.getDeclaredMethod("updateShooterForCurrentVolley",double.class);held.setAccessible(true);
  double oneRpm=value(shot(85,135),"rpm");ShooterSubsystem2026.INSTANCE.spinUp(oneRpm);
  put(seq,"active",true);put(seq,"feedStartNanos",1L);put(seq,"sequenceCount",1);
  held.invoke(teleop,oneRpm);count(0);held.invoke(teleop,value(shot(85,135),"rpm"));
  close("count clearing cannot drop active one-ballRPM",oneRpm,ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm());
  put(seq,"active",false);held.invoke(teleop,value(shot(85,135),"rpm"));
  close("volley completion resumes normal calculation",oneRpm-75,ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm());
  for(double[] p:new double[][]{{78.271,134.7253,-1.25},{92.1761,135.8258,-1.25},{85,135,-1.25},{75.271,135,-.625},{85,131.7253,-.625},{72.271,135,0},{85,128.7253,0},{85,9,0}}){
   PositionAimTable2026.UPPER_WALL_LEFT_AIM_ENABLED=false;Object before=shot(p[0],p[1]);
   PositionAimTable2026.UPPER_WALL_LEFT_AIM_ENABLED=true;Object after=shot(p[0],p[1]);
   close("upper-wall final X trim",p[2],value(after,"aimX")-value(before,"aimX"));
   close("wall trim preserves Y",value(before,"aimY"),value(after,"aimY"));
   close("wall trim preserves RPM",value(before,"rpm"),value(after,"rpm"));
  }
  close("approved corner final target",69.55681732299973,value(shot(10.3387,133.0183),"aimX"));
  close("approved lower corner now68",68,value(shot(10.338682640255906,10.98165076548659),"aimX"));
  close("other upper corner keeps80",80,value(shot(6.5337251678226504,129.4290411040539),"aimX"));
  double cross=10.3387+(value(shot(10.3387,133.0183),"aimX")-10.3387)*(92-133.0183)/(86-133.0183);
  close("corner ray crosses picture guide at62",62,cross);
  PositionAimTable2026.UPPER_CORNER_TARGET_X=Double.NaN;boolean invalid=false;
  try{PositionAimTable2026.validateConfiguration();}catch(IllegalArgumentException e){invalid=true;}
  check("invalid corner target rejected",invalid);PositionAimTable2026.UPPER_CORNER_TARGET_X=69.55681732299973;
  System.out.println("Passed "+checks+" single-ball and upper-wall integration checks.");
 }
 static Object shot(double x,double y)throws Exception{return calculate.invoke(null,new Pose(x,y,0));}
 static void count(int c)throws Exception{Object i=IntakeWithSensorsSubsystem2026.INSTANCE;String[] names={"shooterPositionOccupied","middleHighPositionOccupied","middleLowPositionOccupied","intakeEntryPositionOccupied"};for(int n=0;n<4;n++)put(i,names[n],c>n);}
 static void put(Object o,String name,Object val)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);f.set(o,val);}
 static double value(Object o,String name)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);return f.getDouble(o);}
 static void close(String name,double a,double b){check(name,Math.abs(a-b)<1e-7);}
 static void check(String name,boolean ok){checks++;if(!ok)throw new AssertionError(name);}
}

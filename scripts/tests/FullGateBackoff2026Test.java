import java.lang.reflect.*;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.IntakeWithSensorsSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.ShotSequenceController2026;
public final class FullGateBackoff2026Test {
 static int checks,mask=15;static double gate;static double[] powers=new double[3],velocities=new double[3];
 static IntakeWithSensorsSubsystem2026 intake=IntakeWithSensorsSubsystem2026.INSTANCE;static Method apply;
 public static void main(String[] args)throws Exception {
  install();apply=IntakeWithSensorsSubsystem2026.class.getDeclaredMethod("applyOutputs",long.class);apply.setAccessible(true);
  check("backoff enabled",IntakeWithSensorsSubsystem2026.ENABLE_FULL_GATE_BACKOFF);
  intake.stopAll();intake.setPreopenGateWhenFull(true);intake.intakeForward();intake.setBallCount(4);
  tickAt(1);closed("gate closed during pulse");check("pulse active",intake.isFullGateBackoffActive());
  check("intake tiny reverse",intake.getAppliedIntakeRpm()==-1750);
  check("transfer tiny reverse",intake.getAppliedTransferRpm()==-1750);
  check("feeder tiny reverse",intake.getAppliedFeederRpm()==-1750);
  check("pulse is not driver jam reverse",!intake.isJamReversing());
  intake.setPreparingShotGate(true);tickAt(1.015);closed("RT preparation cannot open gate during backoff");
  mask=7;tickAt(1.09);check("pulse count is not rebased by beam movement",intake.getBallCount()==4);closed("gate still closed before100ms");
  tickAt(1.101);open("pulse completion preopens gate");stopped("all motors stop after pulse");
  check("pulse completed",!intake.isFullGateBackoffActive()&&intake.getFullGateBackoffState().equals("COMPLETE"));
  intake.setPreparingShotGate(false);
  long stamp=intake.getShotGateCommandNanos();tickAt(1.4);check("full load does not repulse",!intake.isFullGateBackoffActive());
  check("opening age stable",stamp==intake.getShotGateCommandNanos());
  intake.setWaitingForShotPermission(true);tickAt(1.45);open("permission wait holds preopened gate");stopped("permission wait does not advance balls");
  intake.setWaitingForShotPermission(false);intake.setPreparingShotGate(true);tickAt(1.46);
  check("actual gate age survives preparation",stamp==intake.getShotGateCommandNanos());
  intake.setFeedingToShooter(true);tickAt(1.47);check("feeding never runs backoff",!intake.isFullGateBackoffActive());
  intake.stopAll();mask=15;intake.setPreopenGateWhenFull(true);intake.intakeForward();intake.setBallCount(4);tickAt(2);
  intake.setJamReversing(true);tickAt(2.01);closed("driver reverse closes gate");check("driver reverse interrupts pulse",!intake.isFullGateBackoffActive());
  intake.stopAll();intake.setPreopenGateWhenFull(true);intake.intakeForward();intake.setBallCount(4);tickAt(3);
  intake.stopIntake();tickAt(3.01);closed("X closes gate and interrupts pulse");stopped("X stops all motors");
  intake.intakeForward();intake.setBallCount(4);tickAt(4);intake.setPreopenGateWhenFull(false);tickAt(4.01);closed("live disable closes gate");check("live disable cancels pulse",!intake.isFullGateBackoffActive());
  IntakeWithSensorsSubsystem2026.FULL_GATE_BACKOFF_RPM=Double.NaN;boolean bad=false;
  try{IntakeWithSensorsSubsystem2026.validateConfiguration();}catch(IllegalArgumentException ex){bad=true;}
  check("invalid pulse rejected at Init",bad);IntakeWithSensorsSubsystem2026.FULL_GATE_BACKOFF_RPM=1750;
  System.out.println("Passed "+checks+" full-gate backoff checks.");
 }
 static void tickAt(double seconds)throws Exception{apply.invoke(intake,(long)(seconds*1e9));}
 static void tick()throws Exception{apply.invoke(intake,System.nanoTime());}
 static void stopped(String n){for(double v:velocities)check(n,v==0);}
 static void open(String n){check(n,Math.abs(gate-IntakeWithSensorsSubsystem2026.GATE_OPEN_POSITION)<1e-9);}
 static void closed(String n){check(n,Math.abs(gate-IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION)<1e-9);}
 static void check(String n,boolean ok){checks++;if(!ok)throw new AssertionError(n);}
 static void put(String n,Object v)throws Exception{Field f=IntakeWithSensorsSubsystem2026.class.getDeclaredField(n);f.setAccessible(true);f.set(intake,v);}
 static void install()throws Exception {
  String[] names={"intakeMotor","transferMotor","feederMotor"};
  for(int i=0;i<3;i++){final int k=i;put(names[i],Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),new Class<?>[]{DcMotorEx.class},(p,m,a)->{
   if(m.getName().equals("setPower")){powers[k]=(Double)a[0];return null;}
   if(m.getName().equals("setVelocity")){velocities[k]=(Double)a[0];return null;}
   throw new AssertionError(m.getName());}));}
  String[] beams={"ballAtShooterBeam","ballInMiddleHighBeam","ballInMiddleLowBeam","ballAtIntakeEntryBeam"};
  for(int i=0;i<4;i++){final int bit=1<<i;put(beams[i],Proxy.newProxyInstance(DigitalChannel.class.getClassLoader(),new Class<?>[]{DigitalChannel.class},(p,m,a)->{
   if(m.getName().equals("getState"))return (mask&bit)==0;throw new AssertionError(m.getName());}));}
  put("shooterGate",Proxy.newProxyInstance(Servo.class.getClassLoader(),new Class<?>[]{Servo.class},(p,m,a)->{
   if(m.getName().equals("setPosition")){gate=(Double)a[0];return null;}if(m.getName().equals("getPosition"))return gate;throw new AssertionError(m.getName());}));
 }
}

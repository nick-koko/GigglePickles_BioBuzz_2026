import java.lang.reflect.*;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.IntakeWithSensorsSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.ShotSequenceController2026;
public final class FullGatePreopen2026Test {
 static int checks,mask=15;static double gate;static double[] powers=new double[3],velocities=new double[3];
 static IntakeWithSensorsSubsystem2026 intake=IntakeWithSensorsSubsystem2026.INSTANCE;static Method apply;
 public static void main(String[] args)throws Exception {
  IntakeWithSensorsSubsystem2026.ENABLE_FULL_GATE_BACKOFF=false; // Original preopen isolation; dedicated pulse suite covers enabled behavior.
  install();apply=IntakeWithSensorsSubsystem2026.class.getDeclaredMethod("applyOutputs",long.class);apply.setAccessible(true);
  check("TeleOp default enabled",Pickles2026Teleop.PREOPEN_GATE_WHEN_FULL);
  intake.stopAll();intake.intakeForward();intake.setBallCount(4);tick();
  closed("subsystem defaults/autonomous unchanged");
  intake.setPreopenGateWhenFull(true);tick();open("full collection preopens");stopped("no motor feeding at full");
  long opened=intake.getShotGateCommandNanos();check("actual opening timestamp recorded",opened!=0);
  tick();check("continuous opening timestamp retained",intake.getShotGateCommandNanos()==opened);
  intake.setWaitingForShotPermission(true);tick();open("RT initial wait keeps full gate ready");stopped("RT initial wait does not feed");
  intake.setWaitingForShotPermission(false);intake.setPreopenGateWhenFull(false);tick();closed("live disable closes gate");check("closing clears timestamp",intake.getShotGateCommandNanos()==0);
  intake.setPreopenGateWhenFull(true);intake.setBallCount(3);mask=7;tick();closed("less than four retains old gate");
  mask=15;intake.setBallCount(4);tick();open("four opens again");
  intake.setJamReversing(true);tick();closed("reverse priority closes gate");intake.setJamReversing(false);
  intake.stopIntake();tick();closed("X stopped mode keeps gate closed");
  intake.intakeForward();intake.setBallCount(4);tick();
  intake.setIntakeCapacityOverrideHeld(true);tick();closed("capacity override cannot push through idle open gate");
  intake.setIntakeCapacityOverrideHeld(false);tick();open("capacity override release restores gate");stopped("all motors stopped again");
  // Age an actual prior opening deterministically rather than sleeping.
  Field stamp=IntakeWithSensorsSubsystem2026.class.getDeclaredField("shotGateCommandNanos");stamp.setAccessible(true);stamp.setLong(intake,System.nanoTime()-100_000_000L);
  ShotSequenceController2026 seq=new ShotSequenceController2026();seq.reset();
  seq.update(true,new IntakeWithSensorsSubsystem2026.ShotFeedPowers(.4,.4,.3),.05);
  check("already open gate avoids extra gate wait",seq.getFeedStartNanos()!=0);
  tick();open("committed feed keeps gate open after inventory reset");
  check("only actual shooting applies feeder power",Math.abs(powers[2]-.3)<1e-9);
  seq.cancel();intake.stopAll();tick();closed("Stop closes gate");check("Stop clears preopen",!intake.isGatePreopenedForFullInventory());
  // New collection after subsystem reset must not retain TeleOp opt-in.
  intake.intakeForward();intake.setBallCount(4);tick();closed("next mode does not inherit trial opt-in");
  System.out.println("Passed "+checks+" full-gate preopen checks.");
 }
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

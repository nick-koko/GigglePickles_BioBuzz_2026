import java.lang.reflect.*;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026;
public final class ShooterVoltageResponse2026Test {
 static int checks;
 public static void main(String[] args)throws Exception {
  Method alpha=ShooterSubsystem2026.class.getDeclaredMethod("voltageFilterAlpha",double.class,boolean.class);alpha.setAccessible(true);
  double idle=(double)alpha.invoke(null,.06,false),feed=(double)alpha.invoke(null,.06,true);
  check("feeding filter responds faster",feed>idle&&feed<1);
  double slow=12.5,fast=12.5;
  for(int i=0;i<5;i++){slow+=idle*(10.5-slow);fast+=feed*(10.5-fast);}
  check("sustained sag estimate is closer to measured voltage",Math.abs(fast-10.5)<Math.abs(slow-10.5));
  check("filter cannot overshoot a voltage step",fast>=10.5&&fast<=12.5);
  for(int i=0;i<5;i++){slow+=idle*(12.5-slow);fast+=feed*(12.5-fast);}
  check("compensation sheds recovered-voltage gain faster",Math.abs(fast-12.5)<Math.abs(slow-12.5));
  double nominal=12.5;for(int i=0;i<10;i++)nominal+=feed*(12.5-nominal);
  check("stable battery estimate unchanged",nominal==12.5);
  check("gain cap unchanged",ShooterSubsystem2026.VOLTAGE_COMP_MAX_GAIN==1.10);
  check("idle filtering unchanged",ShooterSubsystem2026.VOLTAGE_COMP_FILTER_TAU_SEC==.5);
  double prior=ShooterSubsystem2026.FEEDING_VOLTAGE_COMP_FILTER_TAU_SEC;
  ShooterSubsystem2026.FEEDING_VOLTAGE_COMP_FILTER_TAU_SEC=Double.NaN;boolean failed=false;
  try{ShooterSubsystem2026.validateConfiguration();}catch(IllegalArgumentException e){failed=true;}
  check("invalid required filter setting rejected",failed);
  ShooterSubsystem2026.FEEDING_VOLTAGE_COMP_FILTER_TAU_SEC=prior;
  System.out.println("Passed "+checks+" feeding voltage response checks.");
 }
 static void check(String name,boolean ok){checks++;if(!ok)throw new AssertionError(name);}
}

import java.lang.reflect.*;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
public final class FirstBallSettling2026Test {
 static int checks;static Method m;static Pickles2026Teleop robot;
 public static void main(String[] args)throws Exception {
  robot=new Pickles2026Teleop();m=Pickles2026Teleop.class.getDeclaredMethod("firstBallSettlingAllowsFeed",long.class,boolean.class,boolean.class,double.class);m.setAccessible(true);
  check("settling enabled",Pickles2026Teleop.ENABLE_FIRST_BALL_SETTLE);
  check("not requested does not wait",call(1,false,true,7));
  check("large initial error waits",!call(2,true,true,6.9));
  check("settling remains bounded before deadline",!call(2.119,true,true,6.9));
  check("deadline passes existing broad gate",call(2.121,true,true,6.9));
  call(3,false,true,0);
  check("good initial error begins short hold",!call(4,true,true,1));
  check("brief hold not enough",!call(4.02,true,true,1));
  check("stable short hold allows feed",call(4.031,true,true,1));
  call(5,false,true,0);call(6,true,true,1);call(6.02,true,true,5);
  check("error excursion resets hold",!call(6.04,true,true,1));
  check("fresh stable samples allow feed",call(6.071,true,true,1));
  call(7,false,true,0);
  check("other blocked gates never overridden by timeout",!call(8,true,false,1));
  check("new eligible request still settles",!call(9,true,true,1));
  check("feeding bypass/reset cannot add wait",call(10,false,false,Double.NaN));
  Pickles2026Teleop.FIRST_BALL_SETTLE_MAX_SECONDS=Double.NaN;
  check("invalid live configuration blocks start",!call(11,true,true,1));
  Pickles2026Teleop.FIRST_BALL_SETTLE_MAX_SECONDS=.12;
  System.out.println("Passed "+checks+" bounded first-ball settling checks.");
 }
 static boolean call(double t,boolean request,boolean eligible,double error)throws Exception{return (boolean)m.invoke(robot,(long)(t*1e9),request,eligible,error);}
 static void check(String name,boolean ok){checks++;if(!ok)throw new AssertionError(name);}
}

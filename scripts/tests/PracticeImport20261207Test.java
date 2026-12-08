import java.lang.reflect.*;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
public final class PracticeImport20261207Test {
public static void main(String[] args)throws Exception {
if(ShotTable.TUNING_MODE)throw new AssertionError("Normal TeleOp must be selected");
Method m=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);m.setAccessible(true);
double[][] points={
{41.273073211429626,129.95112381582186,62.55638529172121,86.0,3025.3173374870003,0.4,0.4,0.3},
{40.02555066206324,129.7619340551181,60.38935888456259,86.0,3032.3173374870003,0.4,0.4,0.3},
};int checks=0;for(double[] p:points){Object s=m.invoke(null,new Pose(p[0],p[1],0));String[] names={"aimX","aimY","rpm"};for(int i=0;i<3;i++){Field f=s.getClass().getDeclaredField(names[i]);f.setAccessible(true);if(Math.abs(f.getDouble(s)-p[i+2])>1e-7)throw new AssertionError(names[i]+" at "+p[0]+","+p[1]+": "+f.getDouble(s)+" != "+p[i+2]);checks++;}
Field f=s.getClass().getDeclaredField("feedPowers");f.setAccessible(true);Object feed=f.get(s);String[] powers={"intake","transfer","feeder"};for(int i=0;i<3;i++){if(Math.abs(feed.getClass().getField(powers[i]).getDouble(feed)-p[i+5])>1e-8)throw new AssertionError("feed "+powers[i]);checks++;}}System.out.println("Passed "+checks+" measured map import checks.");
}}

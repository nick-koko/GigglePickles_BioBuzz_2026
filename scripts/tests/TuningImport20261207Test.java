import java.lang.reflect.*;
import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
public final class TuningImport20261207Test {
public static void main(String[] args)throws Exception {
if(ShotTable.TUNING_MODE)throw new AssertionError("Normal TeleOp must be selected");
Method m=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class);m.setAccessible(true);
double[][] points={
{38.61632579893578,8.923133189283957,60.13803347841855,58.5,3052.3583009874696,0.4,0.4,0.3},
{77.45888537309303,12.557479978546384,58.45486387593982,58.5,2992.317337487,0.4,0.4,0.3},
{53.71965062899853,10.464810348871186,59.62124693485505,58.5,3032.288624253079,0.4,0.4,0.3},
{43.84273018423967,8.451324222594735,60.76781107718716,58.5,3043.4517272513217,0.4,0.4,0.3},
{33.01210658756767,9.16688934085876,60.546796555227694,58.5,3100.0,0.4,0.4,0.3},
{26.612594484344243,8.688215721310593,62.074017033914146,58.5,3150.0,0.4,0.4,0.3},
{20.11931652159203,8.71631952721303,63.22474966892541,58.5,3180.0,0.4,0.4,0.3},
{14.950973630890134,9.478921965351255,62.89615901034648,58.5,3211.4908633083223,0.4,0.4,0.3},
{10.338682640255906,10.98165076548659,80.0,58.5,3275.0,0.4,0.4,0.3},
{6.5337251678226504,14.570958895946111,80.0,58.5,3275.0,0.4000000000000001,0.4000000000000001,0.3},
};int checks=0;for(double[] p:points){Object s=m.invoke(null,new Pose(p[0],p[1],0));String[] names={"aimX","aimY","rpm"};for(int i=0;i<3;i++){Field f=s.getClass().getDeclaredField(names[i]);f.setAccessible(true);if(Math.abs(f.getDouble(s)-p[i+2])>1e-7)throw new AssertionError(names[i]+" at "+p[0]+","+p[1]+": "+f.getDouble(s)+" != "+p[i+2]);checks++;}
Field f=s.getClass().getDeclaredField("feedPowers");f.setAccessible(true);Object feed=f.get(s);String[] powers={"intake","transfer","feeder"};for(int i=0;i<3;i++){if(Math.abs(feed.getClass().getField(powers[i]).getDouble(feed)-p[i+5])>1e-8)throw new AssertionError("feed "+powers[i]);checks++;}}System.out.println("Passed "+checks+" measured map import checks.");
}}

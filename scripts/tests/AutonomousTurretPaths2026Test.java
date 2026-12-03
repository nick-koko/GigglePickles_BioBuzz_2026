import java.lang.reflect.Field;
import java.lang.reflect.Method;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.groups.CommandGroup;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.FollowPath;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem2026;

/** Actual Pedro geometry and component registration; no connected robot is needed. */
public final class AutonomousTurretPaths2026Test {
    private static int checks;
    public static void main(String[] args) throws Exception {
        var auto = new CloseShootingAloneWithTurret();
        check("normal camera subsystem always registered", hasVision(auto));
        var original = new CloseShootingAlone();
        Path[] route = {auto.gardenintakeFromClose(), auto.gardenToFarShooting(), auto.flowerFar(),
                auto.farShootingFromFlower(), auto.flowerNearFromFar(), auto.closeShootingFromFlower(), auto.parking()};
        for (int i=0;i<route.length;i++) {
            for (int j=0;j<=100;j++) {
                Pose p=route[i].getPoint(j/100.0);
                check("path remains within field", p.getX()>=0 && p.getX()<=144 && p.getY()>=0 && p.getY()<=144);
                check("finite heading", Double.isFinite(route[i].getHeadingGoal(j/100.0)));
            }
            if(i>0) {
                sameLocation("continuous path endpoint", route[i-1].getPoint(1),route[i].getPoint(0));
                sameHeading("continuous intake/shooting heading",route[i-1].getHeadingGoal(1),route[i].getHeadingGoal(0));
            }
        }
        sameHeading("stationary opening is 270 degrees",route[0].getHeadingGoal(0),Math.toRadians(270));
        sameHeading("garden intake faces downfield at 270",route[0].getHeadingGoal(1),Math.toRadians(270));
        near("new garden X",route[0].getPoint(1).getX(),9.5532);
        near("new garden Y",route[0].getPoint(1).getY(),7.3203);
        sameHeading("garden turns to 250 at first visualizer boundary",route[0].getHeadingGoal(.5783),Math.toRadians(250));
        sameHeading("garden holds 250 through second boundary",route[0].getHeadingGoal(.8468),Math.toRadians(250));
        sameHeading("garden departure holds 270 through 67.52 percent",route[1].getHeadingGoal(.6752),Math.toRadians(270));
        sameHeading("garden departure finishes turn at 83.76 percent",route[1].getHeadingGoal(.8376),Math.toRadians(125));
        sameHeading("garden departure heading midpoint",route[1].getHeadingGoal((.6752+.8376)/2),Math.toRadians(197.5));
        sameHeading("far flower intake unchanged",route[2].getHeadingGoal(1),Math.PI/2);
        sameHeading("close flower intake unchanged",route[4].getHeadingGoal(1),Math.PI);
        for(int i:new int[]{0,2,4}) {
            Pose before=route[i].getPoint(.999),end=route[i].getPoint(1);
            double tangent=Math.atan2(end.getY()-before.getY(),end.getX()-before.getX());
            double delta=tangent-route[i].getHeadingGoal(1);
            check("pickup approaches through front intake",Math.abs(Math.atan2(Math.sin(delta),Math.cos(delta)))<Math.toRadians(20));
        }
        sameLocation("far shooting location unchanged",route[1].getPoint(1),original.farShooting().getPoint(1));
        sameHeading("far shooter faces opposite direction",route[1].getHeadingGoal(1),original.farShooting().getHeadingGoal(1)+Math.PI);
        sameLocation("close shooting location unchanged",route[5].getPoint(1),original.closeShoot2().getPoint(1));
        sameHeading("close shooter faces opposite direction",route[5].getHeadingGoal(1),original.closeShoot2().getHeadingGoal(1)+Math.PI);
        near("visualizer garden cubic midpoint X",route[0].getPoint(.5).getX(),(54.178+3*31.5941+3*11.6133+9.5532)/8);
        near("visualizer garden cubic midpoint Y",route[0].getPoint(.5).getY(),(7.7849+3*24.4275+3*18.9712+7.3203)/8);
        sameLocation("garden backup connects",auto.gardenBackup().getPoint(0),route[0].getPoint(1));
        sameLocation("garden retry returns to departure",auto.gardenReturn().getPoint(1),route[1].getPoint(0));
        near("backup keeps garden X",auto.gardenBackup().getPoint(1).getX(),9.5532);
        near("backup moves six inches north",auto.gardenBackup().getPoint(1).getY(),13.3203);
        sameHeading("backup keeps intake heading",auto.gardenBackup().getHeadingGoal(1),Math.toRadians(270));
        sameHeading("retry return keeps intake heading",auto.gardenReturn().getHeadingGoal(1),Math.toRadians(270));
        reachable(route[0].getPoint(0),route[0].getHeadingGoal(0));
        reachable(route[1].getPoint(1),route[1].getHeadingGoal(1));
        reachable(route[3].getPoint(1),route[3].getHeadingGoal(1));
        reachable(route[5].getPoint(1),route[5].getHeadingGoal(1));

        String[] fields={"gardenPath","gardenToFarPath","flowerFarPath","farReturnPath","flowerNearPath","closeReturnPath","parkingPath"};
        for(int i=0;i<fields.length;i++)set(auto,fields[i],new PathChain(route[i]));
        set(auto,"gardenBackupPath",new PathChain(auto.gardenBackup()));
        set(auto,"gardenReturnPath",new PathChain(auto.gardenReturn()));
        Method sequence=auto.getClass().getDeclaredMethod("autonomousSequence");sequence.setAccessible(true);
        Command[] opening=((CommandGroup)sequence.invoke(auto)).getCommands();
        for(int i=0;i<5;i++)check("no chassis path before preload feed",!containsDrive(opening[i]));
        check("first collection drives to garden",containsDrive(opening[5]));
        System.out.println("Passed "+checks+" turret autonomous path/component checks.");
    }
    private static boolean hasVision(CloseShootingAloneWithTurret auto) {
        return auto.getComponents().stream().filter(c->c instanceof SubsystemComponent)
                .map(c->(SubsystemComponent)c).anyMatch(c->c.getSubsystems().contains(HiveVisionSubsystem2026.INSTANCE));
    }
    private static void reachable(Pose p,double heading) {
        double x=p.getX()>Pickles2026Teleop.SHOOT_TARGET_X_SPLIT ? Pickles2026Teleop.SHOOT_TARGET_X_AFTER : Pickles2026Teleop.SHOOT_TARGET_X;
        double y=p.getY()>Pickles2026Teleop.SHOOT_TARGET_Y_SPLIT ? Pickles2026Teleop.SHOOT_TARGET_Y_ABOVE_SPLIT : Pickles2026Teleop.SHOOT_TARGET_Y;
        double delta=Math.atan2(y-p.getY(),x-p.getX())-heading;
        double turret=Math.toDegrees(Math.atan2(Math.sin(delta),Math.cos(delta))) * TurretSubsystem2026.ROBOT_FRONT_RELATIVE_SIGN
                + TurretSubsystem2026.ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES;
        turret=Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(turret)),Math.cos(Math.toRadians(turret))));
        check("shooting target within turret travel",turret>=TurretSubsystem2026.MIN_ANGLE_DEGREES && turret<=TurretSubsystem2026.MAX_ANGLE_DEGREES);
    }
    private static boolean containsDrive(Command c) {
        if(c instanceof FollowPath)return true;
        if(c instanceof CommandGroup)for(Command child:((CommandGroup)c).getCommands())if(containsDrive(child))return true;
        return false;
    }
    private static void set(Object target,String name,Object value)throws Exception {
        Field f=target.getClass().getDeclaredField(name);f.setAccessible(true);f.set(target,value);
    }
    private static void sameLocation(String name,Pose a,Pose b){near(name,a.getX(),b.getX());near(name,a.getY(),b.getY());}
    private static void sameHeading(String name,double a,double b){near(name,Math.atan2(Math.sin(a-b),Math.cos(a-b)),0);}
    private static void near(String name,double a,double b){check(name,Math.abs(a-b)<1e-8);}
    private static void check(String name,boolean ok){if(!ok)throw new AssertionError(name);checks++;}
}

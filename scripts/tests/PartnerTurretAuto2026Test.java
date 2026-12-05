import java.lang.reflect.Field;
import java.lang.reflect.Method;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.groups.CommandGroup;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.FollowPath;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.subsystems.*;

/** Actual Pedro paths and production command trees, without connected robot hardware. */
public final class PartnerTurretAuto2026Test {
    private static int checks;
    public static void main(String[] args) throws Exception {
        CloseWithPartnerWithTurret auto = new CloseWithPartnerWithTurret();
        CloseShootingAloneWithTurret alone = new CloseShootingAloneWithTurret();
        CloseWithPartner original = new CloseWithPartner();
        Path[] paths = {auto.gardenintakeFromClose(), auto.gardenBackup(), auto.gardenReturn(),
                auto.gardenToFarShooting(), auto.flowerNearFromFar(), auto.closeShoot2(),
                auto.flowerNearFromClose(), auto.closeShoot3FromFlowerNear(), auto.parking(), auto.parkingFromFlowerNear()};
        for (Path path : paths) for (int i=0;i<=100;i++) {
            double t=i/100.0;Pose p=path.getPoint(t);
            check("finite field position", Double.isFinite(p.getX()) && Double.isFinite(p.getY())
                    && p.getX()>=0 && p.getX()<=144 && p.getY()>=0 && p.getY()<=144);
            check("finite interpolated heading", Double.isFinite(path.getHeadingGoal(t)));
        }
        samePath("direct garden copied from tested turret auto", auto.gardenintakeFromClose(), alone.gardenintakeFromClose());
        samePath("same garden backup", auto.gardenBackup(), alone.gardenBackup());
        samePath("same garden return", auto.gardenReturn(), alone.gardenReturn());
        samePose("opening uses same turret start", paths[0].getPoint(0), paths[0].getHeadingGoal(0),
                alone.gardenintakeFromClose().getPoint(0), alone.gardenintakeFromClose().getHeadingGoal(0));

        joined("direct approach enters same retry", auto.gardenintakeFromClose(), auto.gardenBackup());
        joined("retry backup to return", auto.gardenBackup(), auto.gardenReturn());
        joined("retry to close shot", auto.gardenReturn(), auto.closeShoot2());
        joined("garden without retry to close shot", auto.gardenintakeFromClose(), auto.closeShoot2());
        joined("garden without retry to far shot", auto.gardenintakeFromClose(), auto.gardenToFarShooting());
        joined("garden retry to far shot", auto.gardenReturn(), auto.gardenToFarShooting());
        joined("far shot to near flower", auto.gardenToFarShooting(), auto.flowerNearFromFar());
        joined("help flower to close shot", auto.flowerNearFromFar(), auto.closeShoot3FromFlowerNear());
        joined("close shot to near flower", auto.closeShoot2(), auto.flowerNearFromClose());
        joined("flower to final close shot", auto.flowerNearFromClose(), auto.closeShoot3FromFlowerNear());
        joined("final close shot to park", auto.closeShoot3FromFlowerNear(), auto.parking());
        joined("late flower pickup to park", auto.flowerNearFromClose(), auto.parkingFromFlowerNear());
        sameLocation("far shooting XY preserved", auto.gardenToFarShooting().getPoint(1), original.farShooting().getPoint(1));
        sameLocation("close shooting XY preserved", auto.closeShoot2().getPoint(1), original.closeShoot2().getPoint(1));
        sameLocation("near flower XY preserved", auto.flowerNearFromFar().getPoint(1), original.flowerNear().getPoint(1));
        sameLocation("final pickup XY preserved", auto.flowerNearFromClose().getPoint(1), original.flowerNearFromClose().getPoint(1));
        sameHeading("far shot rear-facing chassis", auto.gardenToFarShooting().getHeadingGoal(1), Math.toRadians(117));
        sameHeading("close shot rear-facing chassis", auto.closeShoot2().getHeadingGoal(1), Math.toRadians(250));
        for (Path pickup : new Path[]{auto.flowerNearFromFar(), auto.flowerNearFromClose(), auto.gardenintakeFromClose()}) {
            Pose before=pickup.getPoint(.999),end=pickup.getPoint(1);
            double tangent=Math.atan2(end.getY()-before.getY(),end.getX()-before.getX());
            check("pickup enters through intake", Math.abs(wrap(tangent-pickup.getHeadingGoal(1)))<Math.toRadians(20));
        }
        // The close path keeps the team's quadratic exit loop, rather than reverting to a line.
        Field control=auto.getClass().getDeclaredField("closeShoot2Control1");control.setAccessible(true);
        Pose loop=(Pose)control.get(auto),a=auto.closeShoot2().getPoint(0),b=auto.closeShoot2().getPoint(1);
        Pose middle=auto.closeShoot2().getPoint(.5);
        close("close exit retains loop control X",middle.getX(),(a.getX()+2*loop.getX()+b.getX())/4);
        close("close exit retains loop control Y",middle.getY(),(a.getY()+2*loop.getY()+b.getY())/4);
        Pose closeFirst=auto.closeShoot2().getPoint(.00001),farFirst=auto.gardenToFarShooting().getPoint(.00001);
        double closeTangent=Math.atan2(closeFirst.getY()-a.getY(),closeFirst.getX()-a.getX());
        double farTangent=Math.atan2(farFirst.getY()-a.getY(),farFirst.getX()-a.getX());
        check("help garden exit shares the loop departure direction",Math.abs(wrap(closeTangent-farTangent))<Math.toRadians(.1));
        check("both garden exits initially back away from the wall",closeFirst.getY()>a.getY() && farFirst.getY()>a.getY());
        Path[] shots={auto.gardenintakeFromClose(), auto.gardenToFarShooting(), auto.closeShoot2(), auto.closeShoot3FromFlowerNear()};
        for (int i=0;i<shots.length;i++) {
            Path path=shots[i];boolean opening=i==0;
            Pose p=path.getPoint(opening?0:1);double heading=path.getHeadingGoal(opening?0:1);
            double bearing=Math.atan2(AutonomousShooterRpm2026.shotMapAimY(p)-p.getY(),
                    AutonomousShooterRpm2026.shotMapAimX(p)-p.getX());
            double relative=Math.toDegrees(wrap(bearing-heading-Math.toRadians(
                    TurretSubsystem2026.ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES)));
            check("shooting target reachable without a full turret sweep", relative>=TurretSubsystem2026.MIN_ANGLE_DEGREES
                    &&relative<=TurretSubsystem2026.MAX_ANGLE_DEGREES);
        }
        boolean hasVision=auto.getComponents().stream().filter(c->c instanceof SubsystemComponent)
                .map(c->(SubsystemComponent)c).anyMatch(c->c.getSubsystems().contains(HiveVisionSubsystem2026.INSTANCE));
        check("normal vision hardware initialization retained",hasVision);
        seedPaths(auto);
        for(boolean help:new boolean[]{true,false}) {
            set(auto,"helpShootFar",help);
            Command[] sequence=((CommandGroup)invoke(auto,"autonomousSequence")).getCommands();
            check("both strategies retain preload-first sequencing",sequence.length==2);
            check("preloads never drive chassis",!containsDrive(sequence[0]));
        }
        Command shot=(Command)invoke(auto,"shoot",new Class<?>[]{double.class},.8);
        Command[] shotSteps=((CommandGroup)shot).getCommands();
        check("alignment precedes shared shooting command",shotSteps.length==2 && containsWait(shotSteps[0]));
        long now=System.nanoTime();
        set(auto,"startPressedNanos",now-10_000_000_000L);
        set(auto,"firstVolleyDoneNanos",now-3_000_000_000L);
        double elapsed=(double)invoke(auto,"secondsSinceFirstVolley");
        check("partner clock begins at preload feed completion",elapsed>=3 && elapsed<3.5);
        set(auto,"startPressedNanos",System.nanoTime()-(long)((CloseWithPartnerWithTurret.LATEST_FINAL_CLOSE_SHOT_START_SECONDS+.5)*1e9));
        check("late final shot still skipped",!(boolean)invoke(auto,"hasTimeForFinalCloseShot"));
        set(auto,"startPressedNanos",System.nanoTime());
        check("early final shot still allowed",(boolean)invoke(auto,"hasTimeForFinalCloseShot"));
        System.out.println("Passed "+checks+" partner turret autonomous checks.");
    }

    private static void seedPaths(CloseWithPartnerWithTurret auto)throws Exception {
        String[] fields={"gardenToFarPath","flowerNearFromFarPath","gardenintakeFromClosePath",
                "gardenBackupPath","gardenReturnPath","closeshoot2Path","flowerNearFromClosePath",
                "closeShoot3FromFlowerNearPath","parkingPath","parkingFromFlowerNearPath"};
        Path[] paths={auto.gardenToFarShooting(),auto.flowerNearFromFar(),auto.gardenintakeFromClose(),
                auto.gardenBackup(),auto.gardenReturn(),auto.closeShoot2(),auto.flowerNearFromClose(),
                auto.closeShoot3FromFlowerNear(),auto.parking(),auto.parkingFromFlowerNear()};
        for(int i=0;i<fields.length;i++)set(auto,fields[i],new PathChain(paths[i]));
    }
    private static boolean containsDrive(Command c) {
        if(c instanceof FollowPath)return true;
        if(c instanceof CommandGroup)for(Command child:((CommandGroup)c).getCommands())if(containsDrive(child))return true;
        return false;
    }
    private static boolean containsWait(Command c) {
        if(c instanceof WaitUntil)return true;
        if(c instanceof CommandGroup)for(Command child:((CommandGroup)c).getCommands())if(containsWait(child))return true;
        return false;
    }
    private static Object invoke(Object target,String name)throws Exception {return invoke(target,name,new Class<?>[0]);}
    private static Object invoke(Object target,String name,Class<?>[] types,Object...args)throws Exception {
        Method m=target.getClass().getDeclaredMethod(name,types);m.setAccessible(true);return m.invoke(target,args);
    }
    private static void set(Object target,String name,Object value)throws Exception {
        Field f=target.getClass().getDeclaredField(name);f.setAccessible(true);f.set(target,value);
    }
    private static void samePath(String name,Path a,Path b) {
        for(int i=0;i<=100;i++)samePose(name,a.getPoint(i/100.0),a.getHeadingGoal(i/100.0),b.getPoint(i/100.0),b.getHeadingGoal(i/100.0));
    }
    private static void joined(String name,Path before,Path after) {samePose(name,before.getPoint(1),before.getHeadingGoal(1),after.getPoint(0),after.getHeadingGoal(0));}
    private static void samePose(String name,Pose a,double ah,Pose b,double bh) {sameLocation(name,a,b);sameHeading(name,ah,bh);}
    private static void sameLocation(String name,Pose a,Pose b) {close(name,a.getX(),b.getX());close(name,a.getY(),b.getY());}
    private static void sameHeading(String name,double a,double b) {close(name,wrap(a-b),0);}
    private static double wrap(double radians) {return Math.atan2(Math.sin(radians),Math.cos(radians));}
    private static void close(String name,double a,double b) {check(name,Math.abs(a-b)<1e-8);}
    private static void check(String name,boolean condition) {checks++;if(!condition)throw new AssertionError(name);}
}

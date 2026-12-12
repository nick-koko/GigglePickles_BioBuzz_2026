package org.firstinspires.ftc.teamcode.pedroPathing;

import java.lang.reflect.*;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.*;
import dev.nextftc.core.commands.Command;
import dev.nextftc.extensions.pedro.PedroComponent;
import org.firstinspires.ftc.teamcode.subsystems.*;

/** Exercise garden detection, real reverse outputs, backup limits and one-attempt cancellation. */
public final class GardenRecovery2026Test {
    static int checks;
    static double[] velocity = new double[3];
    static double gate;
    static final IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
    public static void main(String[] args) throws Exception {
        FarWithPartnerWithTurret.GardenMotionWatch w = new FarWithPartnerWithTurret.GardenMotionWatch();
        Pose p = new Pose(20,20,0);
        eq("first sample", "", w.update(1_000_000_000L,p,true,0,0));
        eq("normal pause", "", w.update(1_700_000_000L,p,true,0,0));
        eq("stuck", "CHASSIS_STUCK", w.update(1_800_000_000L,p,true,0,0));
        eq("stationary collection allowed", "", w.update(3_000_000_000L,p,false,0,0));
        w = new FarWithPartnerWithTurret.GardenMotionWatch();
        w.update(1_000_000_000L,p,true,0,0);
        eq("translation resets window", "", w.update(2_000_000_000L,new Pose(21,20,0),true,0,0));
        eq("turning resets window", "", w.update(3_000_000_000L,new Pose(21,20,.2),true,0,0));
        w = new FarWithPartnerWithTurret.GardenMotionWatch();
        w.update(1_000_000_000L,p,false,4000,0);
        eq("motor startup allowance", "", w.update(1_300_000_000L,p,false,4000,0));
        w.update(1_410_000_000L,p,false,4000,0);
        eq("brief load allowed", "", w.update(1_700_000_000L,p,false,4000,0));
        eq("sustained stall", "INTAKE_STALL", w.update(1_800_000_000L,p,false,4000,0));
        eq("capacity stop resets stall", "", w.update(3_000_000_000L,p,false,0,0));
        eq("new start allowed", "", w.update(3_100_000_000L,p,false,4000,0));
        eq("healthy motor resets stall", "", w.update(4_100_000_000L,p,false,4000,3000));
        eq("invalid pose", "INVALID_POSE", w.update(5_000_000_000L,new Pose(Double.NaN,0,0),true,0,0));

        Class<?> u=Class.forName("sun.misc.Unsafe");Field uf=u.getDeclaredField("theUnsafe");uf.setAccessible(true);
        FakeFollower f=(FakeFollower)u.getMethod("allocateInstance",Class.class).invoke(uf.get(null),FakeFollower.class);
        f.pose=new Pose(7.5,6.33,Math.toRadians(270));setStatic(PedroComponent.class,"_follower",f);
        for(int i=0;i<3;i++){
            int index=i;
            set(intake,new String[]{"intakeMotor","transferMotor","feederMotor"}[i],
                Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),new Class<?>[]{DcMotorEx.class},(proxy,m,a)->{
                    if(m.getName().equals("setVelocity"))velocity[index]=(double)a[0];
                    if(m.getName().equals("getVelocity"))return 3000.0;
                    if(m.getReturnType()==double.class)return 0.0;
                    if(m.getReturnType()==int.class)return 0;
                    if(m.getReturnType()==boolean.class)return false;
                    return null;
                }));
        }
        for(String sensor:new String[]{"ballAtShooterBeam","ballInMiddleHighBeam","ballInMiddleLowBeam","ballAtIntakeEntryBeam"})
            set(intake,sensor,Proxy.newProxyInstance(DigitalChannel.class.getClassLoader(),new Class<?>[]{DigitalChannel.class},
                    (proxy,m,a)-> m.getReturnType()==boolean.class ? true : null));
        set(intake,"shooterGate",Proxy.newProxyInstance(Servo.class.getClassLoader(),new Class<?>[]{Servo.class},(proxy,m,a)->{
            if(m.getName().equals("setPosition"))gate=(double)a[0];return null;
        }));
        FarWithPartnerWithTurret auto=new FarWithPartnerWithTurret();
        intake.setBallCount(2);
        Command backup=(Command)invoke(auto,"backOutOfGarden");
        backup.start();
        check("reverse intake only",velocity[0]<0&&velocity[1]==0&&velocity[2]==0);
        check("closed gate",Math.abs(gate-IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION)<1e-9);
        check("backup goes away from garden",Math.abs(f.path.endPose().getY()-12.33)<1e-9);
        set(backup,"started",System.nanoTime()-1_100_000_000L);
        backup.update();
        check("blocked backup terminates",backup.isDone()&&!(boolean)get(auto,"gardenBackupSucceeded"));
        check("backup stops outputs",velocity[0]==0&&velocity[1]==0&&velocity[2]==0&&!f.busy);
        check("stopping preserves inventory",intake.getBallCount()==2);

        backup=(Command)invoke(auto,"backOutOfGarden");backup.start();
        f.pose=new Pose(7.5,12.33,Math.toRadians(270));f.busy=false;
        set(backup,"started",System.nanoTime()-600_000_000L);backup.update();
        check("moving backup permits escape",backup.isDone()&&(boolean)get(auto,"gardenBackupSucceeded"));

        backup=(Command)invoke(auto,"backOutOfGarden");backup.start();backup.stop(true);
        check("Stop/deadline cancels reverse and drive",velocity[0]==0&&velocity[1]==0&&velocity[2]==0&&!f.busy);

        Probe firstRoutine = new Probe();
        Method guardFirst=auto.getClass().getDeclaredMethod("guardGardenRecovery",Command.class);guardFirst.setAccessible(true);
        Command firstGuard=(Command)guardFirst.invoke(auto,firstRoutine);
        firstGuard.start();f.busy=true;firstGuard.update();
        set(get(firstGuard,"watch"),"motionSince",System.nanoTime()-1_000_000_000L);
        firstGuard.update();
        check("first obstruction interrupts original routine",firstRoutine.interrupted);
        check("first obstruction records one attempt",(boolean)get(auto,"gardenRecoveryAttempted"));
        for(int i=0;i<8;i++) firstGuard.update();
        check("recovery actually starts isolated reverse",velocity[0]<0&&velocity[1]==0&&velocity[2]==0);
        firstGuard.stop(true);
        check("cancel whole recovery clears reverse",velocity[0]==0&&!f.busy);

        set(auto,"gardenRecoveryAttempted",true);
        Probe routine=new Probe();
        Method guard=auto.getClass().getDeclaredMethod("guardGardenRecovery",Command.class);guard.setAccessible(true);
        Command guarded=(Command)guard.invoke(auto,routine);guarded.start();f.busy=true;guarded.update();
        set(get(guarded,"watch"),"motionSince",System.nanoTime()-1_000_000_000L);guarded.update();
        check("second obstruction stops child",guarded.isDone()&&routine.interrupted&&!f.busy);
        check("second obstruction starts no backup",velocity[0]==0);
        System.out.println("Passed "+checks+" garden recovery checks.");
    }
    public static final class FakeFollower extends Follower {
        Pose pose;boolean busy;PathChain path;
        private FakeFollower(){super(null,null,null);}
        @Override public Pose getPose(){return pose;}
        @Override public boolean isBusy(){return busy;}
        @Override public void followPath(PathChain p,double power,boolean hold){path=p;busy=true;}
        @Override public void breakFollowing(){busy=false;}
    }
    static final class Probe extends Command {boolean interrupted;@Override public boolean isDone(){return false;}@Override public void stop(boolean b){interrupted=b;}}
    static Object get(Object o,String n)throws Exception {Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);return f.get(o);}
    static void set(Object o,String n,Object v)throws Exception {Field f=o.getClass().getDeclaredField(n);f.setAccessible(true);f.set(o,v);}
    static void setStatic(Class<?> c,String n,Object v)throws Exception {Field f=c.getDeclaredField(n);f.setAccessible(true);f.set(null,v);}
    static Object invoke(Object o,String n)throws Exception {Method m=o.getClass().getDeclaredMethod(n);m.setAccessible(true);return m.invoke(o);}
    static void check(String label,boolean pass){checks++;if(!pass)throw new AssertionError(label);}
    static void eq(String label,String a,String b){check(label,a.equals(b));}
}


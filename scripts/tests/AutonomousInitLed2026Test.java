import java.lang.reflect.*;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.subsystems.LEDControlSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.LEDControlSubsystem2026.LedPreset;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem2026;

/** Actual LED/vision methods with a simulated PWM controller; no sleeps or camera network calls. */
public final class AutonomousInitLed2026Test {
    static int checks;
    static final LEDControlSubsystem2026 leds=LEDControlSubsystem2026.INSTANCE;
    static final HiveVisionSubsystem2026 vision=HiveVisionSubsystem2026.INSTANCE;
    static final double[] positions=new double[2];

    public static void main(String[] args)throws Exception {
        ServoControllerEx controller=(ServoControllerEx)Proxy.newProxyInstance(
                ServoControllerEx.class.getClassLoader(),new Class<?>[]{ServoControllerEx.class},(p,m,a)->{
                    if(m.getName().equals("setServoPosition"))positions[(int)a[0]]=(double)a[1];
                    if(m.getReturnType()==double.class)return 0.;
                    if(m.getReturnType()==int.class)return 0;
                    if(m.getReturnType()==boolean.class)return false;
                    return null;
                });
        put(leds,"led1",new ServoImplEx(controller,0,null));
        put(leds,"led2",new ServoImplEx(controller,1,null));
        put(leds,"pwmMinimumUs",500.);put(leds,"pwmMaximumUs",2500.);
        LEDControlSubsystem2026.AUTOMATIC_BALL_COUNT_DISPLAY=false;
        leds.displayBallCount(3);
        leds.beginAutonomousInit(GlobalRobotData.COLOR.RED);
        preset("RED alliance breathes",LedPreset.PULSE_RED);
        leds.updateAutonomousInit(GlobalRobotData.COLOR.BLUE,false);
        preset("BLUE selection updates immediately",LedPreset.PULSE_BLUE);
        check("boot grace does not warn",!leds.isAutonomousInitCameraWarningActive());

        long now=System.nanoTime();put(leds,"autonomousInitStartedNanos",now-2_000_000_000L);
        put(leds,"lastCameraCommunicationNanos",now-2_000_000_000L);
        leds.updateAutonomousInit(GlobalRobotData.COLOR.BLUE,false);
        check("grace survives more than loss delay",!leds.isAutonomousInitCameraWarningActive());
        put(leds,"autonomousInitStartedNanos",now-4_000_000_000L);
        leds.updateAutonomousInit(GlobalRobotData.COLOR.BLUE,false);
        check("forgotten cable warns after grace",leds.isAutonomousInitCameraWarningActive());
        preset("warning starts purple",LedPreset.PURPLE);
        phase(.22);preset("gap between warning flashes",LedPreset.OFF);
        phase(.35);preset("second warning flash",LedPreset.PURPLE);
        phase(.8);preset("dark between double flashes",LedPreset.OFF);
        phase(2.05);preset("double flash repeats after two seconds",LedPreset.PURPLE);
        leds.updateAutonomousInit(GlobalRobotData.COLOR.RED,false);
        check("alliance changes cannot hide disconnected camera",leds.isAutonomousInitCameraWarningActive());
        leds.updateAutonomousInit(GlobalRobotData.COLOR.RED,true);
        check("reconnection clears warning immediately",!leds.isAutonomousInitCameraWarningActive());
        preset("reconnection restores current alliance",LedPreset.PULSE_RED);
        put(leds,"lastCameraCommunicationNanos",System.nanoTime()-600_000_000L);
        leds.updateAutonomousInit(GlobalRobotData.COLOR.RED,false);
        check("brief dropped frames do not warn",!leds.isAutonomousInitCameraWarningActive());
        put(leds,"lastCameraCommunicationNanos",System.nanoTime()-1_100_000_000L);
        leds.updateAutonomousInit(GlobalRobotData.COLOR.RED,false);
        check("sustained loss after startup warns",leds.isAutonomousInitCameraWarningActive());
        leds.displayBallCount(4);
        leds.endAutonomousInit();
        preset("Play or Stop restores latest count",LedPreset.SNAKE_8);
        leds.updateAutonomousInit(GlobalRobotData.COLOR.BLUE,false);
        preset("late Init updates cannot reactivate after Play",LedPreset.SNAKE_8);
        leds.setShootingFeedback(false,true);preset("normal alignment priority restored",LedPreset.WHITE);
        leds.setShootingFeedback(true,true);preset("normal range warning priority restored",LedPreset.RED);
        leds.setShootingFeedback(false,false);
        leds.beginAutonomousInit(GlobalRobotData.COLOR.BLUE);
        LEDControlSubsystem2026.AUTON_INIT_DISPLAY_ENABLED=false;
        leds.updateAutonomousInit(GlobalRobotData.COLOR.RED,false);
        preset("config switch restores normal display",LedPreset.SNAKE_8);
        LEDControlSubsystem2026.AUTON_INIT_DISPLAY_ENABLED=true;
        leds.endAutonomousInit();

        cameraHealth();invalidSettings();
        System.out.println("Passed "+checks+" autonomous Init LED/communication checks.");
    }
    static void cameraHealth()throws Exception {
        Method sample=HiveVisionSubsystem2026.class.getDeclaredMethod("cacheCameraCommunication",long.class,boolean.class,double.class);
        sample.setAccessible(true);
        put(vision,"lastCommunicationFrameNanos",0L);put(vision,"lastCommunicationTimestamp",Double.NaN);
        check("no camera samples is disconnected",!vision.isCameraCommunicating());
        sample.invoke(vision,System.nanoTime(),false,1.);
        check("stale transport cannot establish health",!vision.isCameraCommunicating());
        sample.invoke(vision,System.nanoTime(),true,Double.NaN);
        check("invalid sample cannot establish health",!vision.isCameraCommunicating());
        put(vision,"state",HiveVisionSubsystem2026.HiveState.UNKNOWN);put(vision,"tagId",-1);
        sample.invoke(vision,System.nanoTime(),true,2.);
        check("fresh stream without tags or hive state is healthy",vision.isCameraCommunicating());
        put(vision,"actualPipeline",9);sample.invoke(vision,System.nanoTime(),true,3.);
        check("different pipeline is still communication",vision.isCameraCommunicating());
        put(vision,"lastCommunicationFrameNanos",System.nanoTime()-2_000_000_000L);
        sample.invoke(vision,System.nanoTime(),true,3.);
        check("repeated frozen frame cannot refresh health",!vision.isCameraCommunicating());
        sample.invoke(vision,System.nanoTime(),true,0.5);
        check("camera reboot timestamp restores communication",vision.isCameraCommunicating());
        put(vision,"lastCommunicationFrameNanos",System.nanoTime()-300_000_000L);
        check("communication ages out even without another poll",!vision.isCameraCommunicating());
    }
    static void invalidSettings() {
        double old=LEDControlSubsystem2026.AUTON_INIT_WARNING_REPEAT_SECONDS;
        for(double bad:new double[]{0,.2,Double.NaN,Double.POSITIVE_INFINITY}){
            LEDControlSubsystem2026.AUTON_INIT_WARNING_REPEAT_SECONDS=bad;
            try{LEDControlSubsystem2026.validateAutonomousInitSettings();throw new AssertionError("bad repeat accepted");}
            catch(IllegalArgumentException expected){checks++;}
        }
        LEDControlSubsystem2026.AUTON_INIT_WARNING_REPEAT_SECONDS=old;
        LEDControlSubsystem2026.validateAutonomousInitSettings();
    }
    static void phase(double seconds)throws Exception {
        put(leds,"cameraWarningStartedNanos",System.nanoTime()-Math.round(seconds*1e9));leds.periodic();
    }
    static void preset(String label,LedPreset expected){
        check(label,leds.getActivePreset()==expected);
        check("both strips synchronized",positions[0]==positions[1]);
        check("correct PWM command",Math.abs(leds.getTargetPulseUs()-expected.centerPulseUs())<1e-6);
    }
    static void put(Object o,String name,Object value)throws Exception {
        Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);f.set(o,value);
    }
    static void check(String label,boolean passed){checks++;if(!passed)throw new AssertionError(label);}
}

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.IntakeWithSensorsSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.IntakeWithSensorsSubsystem2026.ShotFeedPowers;
import org.firstinspires.ftc.teamcode.subsystems.ShotSequenceController2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable.AimPoint;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable.Shot;

/** Synthetic calibration fixtures, never on-robot tuning data. Uses compiled production code. */
public final class ShotTable2026Test {
    private static int checks;
    private static Method calculate;
    private static final IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
    private static final double[] powers = new double[3], velocities = new double[3];

    public static void main(String[] args) throws Exception {
        calculate = Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings", Pose.class);
        calculate.setAccessible(true);
        defaultsAndInterpolation();
        invalidCalibration();
        teleopRoutingAndMotion();
        feedSnapshotAndIsolation();
        singleBallTeleopFeeding();
        aimingPermission();
        chassisAssistControls();
        continuouslyRunningShooter();
        System.out.println("Passed " + checks + " unified shot-table and feed integration checks.");
    }

    private static void defaultsAndInterpolation() {
        // Production calibration may be populated; synthetic fixtures below are independent.
        ShotTable.validateConfiguration();
        ShotTable.ENABLED = false;
        ShotTable.TUNING_MODE = false;
        ShotTable.SHOTS = new Shot[]{};
        ShotTable.AIM_POINTS = new AimPoint[]{};
        check("empty map has no solution", ShotTable.lookupDistance(40) == null && ShotTable.lookupAimX(50) == null);
        fixtures();
        close("exact RPM", 3000, ShotTable.lookupDistance(10).flywheelRpm);
        close("midpoint RPM", 3600, ShotTable.lookupDistance(40).flywheelRpm);
        close("midpoint intake", .45, ShotTable.lookupDistance(40).intakePower);
        close("midpoint transfer", .35, ShotTable.lookupDistance(40).transferPower);
        close("midpoint feeder", .55, ShotTable.lookupDistance(40).feederPower);
        close("quarter interpolation", 3300, ShotTable.lookupDistance(25).flywheelRpm);
        close("robot-X aim interpolation", 55, ShotTable.lookupAimX(50).targetX);
        close("low distance endpoint held", 3000, ShotTable.lookupDistance(0).flywheelRpm);
        close("high distance endpoint held", 4200, ShotTable.lookupDistance(100).flywheelRpm);
        check("out of map explicitly reported", ShotTable.lookupDistance(100).clamped);
        check("exact endpoint is calibrated", !ShotTable.lookupDistance(70).clamped);
        close("high X endpoint held", 52, ShotTable.lookupAimX(120).targetX);
        check("invalid pose gives no result", ShotTable.lookupDistance(Double.NaN) == null
                && ShotTable.lookupDistance(-1) == null && ShotTable.lookupAimX(Double.POSITIVE_INFINITY) == null);
        ShotTable.SHOTS = new Shot[]{new Shot(40, 3200, .4, .3, .5)};
        close("single row holds its settings", 3200, ShotTable.lookupDistance(55).flywheelRpm);
    }

    private static void invalidCalibration() {
        ShotTable.ENABLED = true;
        ShotTable.SHOTS = new Shot[]{new Shot(40, 3200, .4, .3, .5), new Shot(40, 3300, .4, .3, .5)};
        rejects("duplicate distances", ShotTable::validateConfiguration);
        ShotTable.SHOTS = new Shot[]{new Shot(50, 3200, .4, .3, .5), new Shot(40, 3300, .4, .3, .5)};
        rejects("descending distances", ShotTable::validateConfiguration);
        for (double bad : new double[]{-.1, 1.1, Double.NaN, Double.POSITIVE_INFINITY}) {
            ShotTable.SHOTS = new Shot[]{new Shot(40, 3200, bad, .3, .5)};
            rejects("invalid feed power", ShotTable::validateConfiguration);
        }
        ShotTable.SHOTS = new Shot[]{new Shot(40, 0, .4, .3, .5)};
        rejects("zero RPM", ShotTable::validateConfiguration);
        ShotTable.SHOTS = new Shot[]{null};
        rejects("null shot row", ShotTable::validateConfiguration);
        ShotTable.SHOTS = null;
        rejects("null map is invalid selected config", ShotTable::validateConfiguration);
        fixtures();
        ShotTable.AIM_POINTS = new AimPoint[]{new AimPoint(10, 55), new AimPoint(10, 54)};
        rejects("duplicate aim X", ShotTable::validateConfiguration);
        ShotTable.AIM_POINTS = new AimPoint[]{new AimPoint(10, Double.NaN)};
        rejects("invalid target X", ShotTable::validateConfiguration);
        fixtures();
        ShotTable.TUNING_MODE = true;
        ShotTable.TUNING_FEEDER_POWER = 2;
        rejects("invalid selected tuning settings", ShotTable::validateConfiguration);
        ShotTable.TUNING_FEEDER_POWER = .66;
        ShotTable.TUNING_MODE = false;
    }

    private static void teleopRoutingAndMotion() throws Exception {
        fixtures();
        ShotTable.ENABLED = false;
        Pickles2026Teleop.USE_SHOT_TABLE = false;
        Pickles2026Teleop.SHOOTER_RPM_TRIM = 0;
        Object fallback = shot(50, 20);
        close("disabled table preserves regression", Pickles2026Teleop.regressionFlywheelRpm(50, 20), value(fallback, "rpm"));
        close("disabled aim preserves old selection", Pickles2026Teleop.SHOOT_TARGET_X, value(fallback, "aimX"));
        ShotTable.ENABLED = true;
        Pickles2026Teleop.SHOOTER_RPM_TRIM = 25;
        Object near = shot(50, 20), far = shot(50, 124);
        double distance = Pickles2026Teleop.regressionDistanceInches(50, 20);
        close("mapped RPM reaches TeleOp", ShotTable.lookupDistance(distance).flywheelRpm + 25, value(near, "rpm"));
        close("X controls aim separately", 55, value(near, "aimX"));
        close("both halves share distance rows", value(near, "rpm"), value(far, "rpm"));
        close("both halves share X aim rows", value(near, "aimX"), value(far, "aimX"));
        close("near target Y retained", Pickles2026Teleop.SHOOT_TARGET_Y, value(near, "aimY"));
        close("far target Y retained", Pickles2026Teleop.SHOOT_TARGET_Y_ABOVE_SPLIT, value(far, "aimY"));
        ShotFeedPowers selected = (ShotFeedPowers) get(near, "feedPowers");
        close("mapped feeder reaches TeleOp request", ShotTable.lookupDistance(distance).feederPower, selected.feeder);
        double beforeRpm = value(near, "rpm");
        ShotTable.AIM_POINTS = new AimPoint[]{new AimPoint(0, 40), new AimPoint(100, 46)};
        close("aim tuning does not change RPM", beforeRpm, value(shot(50, 20), "rpm"));
        close("aim tuning does not change distance", distance, value(shot(50, 20), "distanceInches"));
        double autonomousBefore = Pickles2026Teleop.regressionFlywheelRpm(50, 20);
        Method motion = Pickles2026Teleop.class.getDeclaredMethod("calculateMovingRpmCompensation",
                Pose.class, calculate.getReturnType(), double.class, double.class);
        motion.setAccessible(true);
        Pickles2026Teleop.ENABLE_MOVING_SHOT_COMPENSATION = true;
        double predictedDistance = Pickles2026Teleop.regressionDistanceInches(50, 20 + 5 * Pickles2026Teleop.SHOOTER_LOOKAHEAD_SECONDS);
        double expected = ShotTable.lookupDistance(predictedDistance).flywheelRpm - value(near, "baseRpm");
        close("moving RPM uses actual map slope", expected, (Double)motion.invoke(null, new Pose(50,20,0),near,0.0,5.0));
        close("stationary motion correction zero", 0, (Double)motion.invoke(null, new Pose(50,20,0),near,0.0,0.0));
        close("invalid velocity ignored", 0, (Double)motion.invoke(null, new Pose(50,20,0),near,Double.NaN,5.0));
        ShotTable.TUNING_MODE = true;
        ShotTable.TUNING_FLYWHEEL_RPM = 3450;
        ShotTable.TUNING_TARGET_X = 56;
        ShotTable.TUNING_INTAKE_POWER = .35;
        Object tuning = shot(50,20);
        close("manual tuning target is exact without trim", 3450, value(tuning,"rpm"));
        close("manual tuning aim is exact", 56, value(tuning,"aimX"));
        close("manual tuning has no hidden motion correction", 0, (Double)motion.invoke(null,new Pose(50,20,0),tuning,0.0,10.0));
        close("autonomous regression ignores TeleOp tuning",autonomousBefore,Pickles2026Teleop.regressionFlywheelRpm(50,20));
        ShotTable.TUNING_MODE = false;
        close("leaving manual tuning restores map",beforeRpm,value(shot(50,20),"rpm"));
        ShotTable.SHOTS = new Shot[]{};
        check("empty distance map uses default feed",get(shot(50,20),"feedPowers")==null);
        close("empty distance map uses old RPM",autonomousBefore+25,value(shot(50,20),"rpm"));
        ShotTable.ENABLED = false;
        Pickles2026Teleop.SHOOTER_RPM_TRIM = 0;
    }

    private static void feedSnapshotAndIsolation() throws Exception {
        installHardware();
        intake.stopAll();intake.intakeForward();intake.periodic();
        double[] collection = velocities.clone();
        double defaultI=IntakeWithSensorsSubsystem2026.SHOOT_INTAKE_POWER;
        double defaultT=IntakeWithSensorsSubsystem2026.SHOOT_TRANSFER_POWER;
        double defaultF=IntakeWithSensorsSubsystem2026.SHOOT_FEEDER_POWER;
        ShotSequenceController2026 sequence = new ShotSequenceController2026();
        sequence.reset();
        ShotFeedPowers initial = new ShotFeedPowers(.3,.25,.4), changed = new ShotFeedPowers(.6,.55,.7);
        sequence.update(true, initial);
        check("mapped volley waits for gate",sequence.isWaitingForGate());
        intake.periodic();
        close("gate preparation stops feeder",0,velocities[2]);
        put(intake,"shotGateCommandNanos",System.nanoTime()-200_000_000L);
        sequence.update(true, changed);intake.periodic();
        close("captured intake survives movement during gate wait",.3,powers[0]);
        close("captured transfer survives movement during gate wait",.25,powers[1]);
        close("captured feeder survives movement during gate wait",.4,powers[2]);
        sequence.update(true, changed);intake.periodic();
        close("feed stays stable throughout volley",.4,powers[2]);
        put(sequence,"feedStartNanos",System.nanoTime()-2_000_000_000L);
        sequence.update(true, changed);intake.periodic();
        check("normal timed completion retained",!sequence.isActive());
        close("collection intake remains independent",collection[0],velocities[0]);
        close("collection transfer remains independent",collection[1],velocities[1]);
        close("collection feeder remains independent",collection[2],velocities[2]);
        check("held permitted trigger does not repeat completed volley",sequence.getSequenceCount()==1);
        sequence.update(false,changed);sequence.update(true,changed);intake.periodic();
        put(intake,"shotGateCommandNanos",System.nanoTime()-200_000_000L);
        sequence.update(true,changed);intake.periodic();
        close("next volley captures new settings",.7,powers[2]);
        intake.setJamReversing(true);sequence.update(true,changed);intake.periodic();
        check("reverse cancels mapped feed",!sequence.isActive()&&!intake.isFeedingToShooter());
        check("reverse commands remain higher priority",velocities[0]<0&&velocities[1]<0&&velocities[2]<0);
        intake.setJamReversing(false);
        // Reproduce the actual TeleOp permission-filtered input with physical RT still held.
        sequence.cancel();sequence.update(false,initial);sequence.update(true,initial);
        check("approved held RT starts again when permission returns",sequence.isActive());
        sequence.cancel();
        sequence.start();intake.periodic();
        put(intake,"shotGateCommandNanos",System.nanoTime()-200_000_000L);
        sequence.update();intake.periodic();
        check("autonomous default entry has no mapped override",sequence.getActiveFeedPowers()==null);
        close("default autonomous intake unchanged",defaultI,powers[0]);
        close("default autonomous transfer unchanged",defaultT,powers[1]);
        close("default autonomous feeder unchanged",defaultF,powers[2]);
        close("shared production intake constant never mutated",defaultI,IntakeWithSensorsSubsystem2026.SHOOT_INTAKE_POWER);
        sequence.cancel();intake.stopAll();
        rejects("invalid per-volley override rejected",()->new ShotFeedPowers(.3,Double.NaN,.4));
    }

    private static void singleBallTeleopFeeding() throws Exception {
        fixtures();
        ShotTable.ENABLED = true;
        ShotTable.TUNING_MODE = false;
        intake.stopAll();
        Pickles2026Teleop teleop = new Pickles2026Teleop();
        ShotSequenceController2026 sequence = (ShotSequenceController2026) get(teleop, "shotSequence");
        sequence.reset();
        Method select = Pickles2026Teleop.class.getDeclaredMethod("selectedFeedPowers", calculate.getReturnType());
        select.setAccessible(true);
        Object settings = shot(50, 20);
        ShotFeedPowers mapped = (ShotFeedPowers) get(settings, "feedPowers");
        for (int count : new int[]{0, 2, 3, 4}) {
            setTrackedCount(count);
            ShotFeedPowers selected = (ShotFeedPowers) select.invoke(teleop, settings);
            close("count " + count + " retains mapped feeder", mapped.feeder, selected.feeder);
        }
        setTrackedCount(1);
        ShotFeedPowers single = (ShotFeedPowers) select.invoke(teleop, settings);
        close("single ball selects faster feeder", .6, single.feeder);
        close("single ball retains intake", mapped.intake, single.intake);
        close("single ball retains transfer", mapped.transfer, single.transfer);
        sequence.update(true, single);
        check("count captured before feed", sequence.getStartBallCount() == 1);
        intake.periodic();
        put(intake, "shotGateCommandNanos", System.nanoTime() - 200_000_000L);
        sequence.update(true, single); intake.periodic();
        check("feeding clears tracked occupancy", intake.getBallCount() == 0);
        ShotFeedPowers retained = (ShotFeedPowers) select.invoke(teleop, settings);
        close("single-ball profile survives count clearing", .6, retained.feeder);
        close("single-ball feeder reaches motor", .6, powers[2]);
        sequence.cancel();
        setTrackedCount(2);
        ShotFeedPowers multi = (ShotFeedPowers) select.invoke(teleop, settings);
        sequence.update(false, multi); sequence.update(true, multi);
        setTrackedCount(1);
        close("multi-ball volley never changes profile midway", mapped.feeder,
                ((ShotFeedPowers) select.invoke(teleop, settings)).feeder);
        sequence.cancel();
        ShotTable.TUNING_MODE = true;
        close("manual tuning retains exact feeder setting", ShotTable.TUNING_FEEDER_POWER,
                ((ShotFeedPowers) select.invoke(teleop, shot(50, 20))).feeder);
        ShotTable.TUNING_MODE = false;
        ShotTable.SINGLE_BALL_FEEDER_POWER = Double.NaN;
        rejects("invalid single-ball power fails validation", ShotTable::validateConfiguration);
        ShotTable.SINGLE_BALL_FEEDER_POWER = .6;
        intake.stopAll();
    }

    private static void aimingPermission() throws Exception {
        Method gate = Pickles2026Teleop.class.getDeclaredMethod("shootingAimAllowsFeed", boolean.class, double.class);
        gate.setAccessible(true);
        Pickles2026Teleop.SHOOT_AIM_TOLERANCE_DEGREES = 8;
        for (double error : new double[]{-8, 0, 8})
            check("reachable aim inside tolerance " + error, (boolean) gate.invoke(null, true, error));
        for (double error : new double[]{-8.01, 8.01, 180, Double.NaN, Double.POSITIVE_INFINITY})
            check("outside or unknown aim blocks " + error, !(boolean) gate.invoke(null, true, error));
        check("clipped unreachable aim blocks even with zero error", !(boolean) gate.invoke(null, false, 0));
        Pickles2026Teleop.SHOOT_AIM_TOLERANCE_DEGREES = Double.NaN;
        check("invalid live tolerance blocks", !(boolean) gate.invoke(null, true, 0));
        Method validate = Pickles2026Teleop.class.getDeclaredMethod("validateShootingFeedbackSettings");
        validate.setAccessible(true);
        boolean rejected = false;
        try { validate.invoke(null); }
        catch (java.lang.reflect.InvocationTargetException expected) {
            rejected = expected.getCause() instanceof IllegalArgumentException;
        }
        check("invalid Init tolerance fails clearly", rejected);
        Pickles2026Teleop.SHOOT_AIM_TOLERANCE_DEGREES = 8;
        ShotSequenceController2026 sequence = new ShotSequenceController2026();
        sequence.reset();
        ShotFeedPowers feed = new ShotFeedPowers(.4, .5, .3);
        // Actual TeleOp passes permission-filtered RT and cancels when aim is lost.
        sequence.update((boolean) gate.invoke(null, true, 0), feed);
        check("aligned held trigger starts", sequence.isActive());
        boolean allowed = (boolean) gate.invoke(null, true, 20);
        if (!allowed) sequence.cancel();
        sequence.update(allowed, feed); intake.periodic();
        check("aim loss cancels volley", !sequence.isActive());
        check("aim loss stops feeding", !intake.isFeedingToShooter());
        sequence.update((boolean) gate.invoke(null, true, 1), feed);
        check("held trigger resumes after alignment returns", sequence.isActive() && sequence.getSequenceCount() == 2);
        sequence.cancel(); intake.stopAll();
    }

    private static void chassisAssistControls() throws Exception {
        Method request = Pickles2026Teleop.class.getDeclaredMethod("chassisAimRequested", boolean.class,
                boolean.class, boolean.class, boolean.class, boolean.class);
        request.setAccessible(true);
        check("held fire assists tracking turret", (boolean) request.invoke(null, true, false, true, false, false));
        check("bumper pre-aim works without firing", (boolean) request.invoke(null, true, true, false, false, false));
        check("release restores manual rotation", !(boolean) request.invoke(null, true, false, false, false, false));
        check("stop suppresses RT assistance", !(boolean) request.invoke(null, true, false, true, true, false));
        check("reverse suppresses RT assistance", !(boolean) request.invoke(null, true, false, true, false, true));
        check("non-turret trigger behavior unchanged", !(boolean) request.invoke(null, false, false, true, false, false));
        check("non-turret bumper still aims chassis", (boolean) request.invoke(null, false, true, false, false, false));
        Method validate = Pickles2026Teleop.class.getDeclaredMethod("validateShootingFeedbackSettings");
        validate.setAccessible(true);
        double margin = Pickles2026Teleop.TURRET_CHASSIS_ASSIST_MARGIN_DEGREES;
        Pickles2026Teleop.TURRET_CHASSIS_ASSIST_MARGIN_DEGREES = Double.NaN;
        boolean rejected = false;
        try { validate.invoke(null); }
        catch (java.lang.reflect.InvocationTargetException expected) {
            rejected = expected.getCause() instanceof IllegalArgumentException;
        }
        Pickles2026Teleop.TURRET_CHASSIS_ASSIST_MARGIN_DEGREES = margin;
        check("invalid chassis assist settings fail Init", rejected);
    }

    private static void continuouslyRunningShooter() throws Exception {
        org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026 shooter =
                org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026.INSTANCE;
        Method command = Pickles2026Teleop.class.getDeclaredMethod("updateShooter", double.class);
        command.setAccessible(true);
        fixtures(); ShotTable.ENABLED = true; ShotTable.TUNING_MODE = false;
        shooter.stop();
        double requested = value(shot(50, 20), "rpm");
        command.invoke(null, requested);
        check("TeleOp starts flywheel without aim or trigger", shooter.isEnabled());
        close("always-running flywheel uses selected mapped RPM", requested, shooter.getTargetFlywheelRpm());
        Method gate = Pickles2026Teleop.class.getDeclaredMethod("shootingAimAllowsFeed", boolean.class, double.class);
        gate.setAccessible(true);
        check("misaligned feed remains blocked", !(boolean) gate.invoke(null, false, 90));
        double moved = value(shot(50, 10), "rpm");
        command.invoke(null, moved);
        close("blocked feeding still updates flywheel RPM", moved, shooter.getTargetFlywheelRpm());
        check("blocked feeding leaves flywheel enabled", shooter.isEnabled());
        shooter.stop();
        command.invoke(null, moved);
        check("next active update re-enables stopped flywheel", shooter.isEnabled());
        shooter.stop();
        check("explicit Stop still disables flywheel", !shooter.isEnabled());
    }

    private static void setTrackedCount(int count) throws Exception {
        String[] fields = {"shooterPositionOccupied", "middleHighPositionOccupied",
                "middleLowPositionOccupied", "intakeEntryPositionOccupied"};
        for (int i = 0; i < fields.length; i++) put(intake, fields[i], i < count);
    }

    private static void fixtures() {
        ShotTable.SHOTS = new Shot[]{new Shot(10,3000,.6,.5,.7),new Shot(70,4200,.3,.2,.4)};
        ShotTable.AIM_POINTS = new AimPoint[]{new AimPoint(0,58),new AimPoint(100,52)};
    }
    private static void installHardware() throws Exception {
        String[] motors={"intakeMotor","transferMotor","feederMotor"};
        for(int i=0;i<3;i++) {
            final int index=i;
            put(intake,motors[i],Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),new Class<?>[]{DcMotorEx.class},(p,m,a)->{
                if(m.getName().equals("setPower")){powers[index]=(double)a[0];return null;}
                if(m.getName().equals("setVelocity")){velocities[index]=(double)a[0];return null;}
                throw new AssertionError("Unexpected motor access: "+m.getName());
            }));
        }
        for(String beam:new String[]{"ballAtShooterBeam","ballInMiddleHighBeam","ballInMiddleLowBeam","ballAtIntakeEntryBeam"})
            put(intake,beam,Proxy.newProxyInstance(DigitalChannel.class.getClassLoader(),new Class<?>[]{DigitalChannel.class},
                    (p,m,a)->{if(m.getName().equals("getState"))return true;throw new AssertionError(m.getName());}));
        put(intake,"shooterGate",Proxy.newProxyInstance(Servo.class.getClassLoader(),new Class<?>[]{Servo.class},
                (p,m,a)->{if(m.getName().equals("setPosition"))return null;throw new AssertionError(m.getName());}));
    }
    private static Object shot(double x,double y)throws Exception{return calculate.invoke(null,new Pose(x,y,0));}
    private static Object get(Object o,String name)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);return f.get(o);}
    private static double value(Object o,String name)throws Exception{return ((Number)get(o,name)).doubleValue();}
    private static void put(Object o,String name,Object value)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);f.set(o,value);}
    private static void rejects(String label,Runnable action){try{action.run();throw new AssertionError(label+" did not fail");}catch(IllegalArgumentException expected){checks++;}}
    private static void close(String label,double expected,double actual){check(label+": "+expected+" vs "+actual,Double.isFinite(actual)&&Math.abs(expected-actual)<1e-7);}
    private static void check(String label,boolean pass){checks++;if(!pass)throw new AssertionError(label);}
}

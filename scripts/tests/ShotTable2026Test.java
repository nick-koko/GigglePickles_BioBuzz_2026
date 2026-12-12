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
    private static double gatePosition;
    private static Method calculate;
    private static final IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
    private static final double[] powers = new double[3], velocities = new double[3];

    public static void main(String[] args) throws Exception {
        Pickles2026Teleop.ENABLE_FIRST_BALL_SETTLE=false;
        ShotTable.ENABLE_SIDE_RPM_CURVES=false; // Synthetic shared-map fixtures; side selection has its own integration suite.
        ShotTable.TUNING_MODE=false;ShotTable.TUNING_FOLLOW_CALCULATED=false;
        ShotTable.ADDITIONAL_RPM_BONUS = 0;
        ShotTable.DISTANCE_RPM_BONUS = 0; // Synthetic tests isolate base interpolation; bonus has boundary checks.
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENFORCE_VISUAL_INTERIOR = false;
        // Existing synthetic X-map cases are independent of the production position calibration.
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENABLED = false;
        calculate = Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings", Pose.class);
        calculate.setAccessible(true);
        lowerLocalRpmTrial();
        ShotTable.ENABLE_LOWER_LOCAL_RPM_TRIMS=false; // Isolate synthetic calibration fixtures.
        upperCenterLocalAimTrial();
        lowerRightLocalAimTrial();
        lowerLocalAimTrial();
        upperLocalAimTrial();
        upperLocalRpmTrial();
        ShotTable.ENABLE_UPPER_LOCAL_RPM_TRIM=false; // Isolate existing synthetic profile fixtures.
        upperLeftLocalRpmTrial();
        ShotTable.ENABLE_UPPER_LEFT_LOCAL_RPM_TRIM=false;
        elapsedAimTrial();
        ShotTable.TELEOP_MAP_AIM_X_OFFSET_INCHES=0; // Existing synthetic fixtures isolate map calibration.
        ShotTable.ENABLE_ELAPSED_AIM_X_OFFSET=false;
        defaultsAndInterpolation();
        invalidCalibration();
        teleopRoutingAndMotion();
        feedSnapshotAndIsolation();
        singleBallTeleopFeeding();
        aimingPermission();
        chassisAssistControls();
        continuouslyRunningShooter();
        fixedAutonomousPreload();
        chassisMotionGate();
        waitingForShotPermission();
        boolean rpmGate = Pickles2026Teleop.ENABLE_SHOOT_RPM_READY_GATE;
        Pickles2026Teleop.ENABLE_SHOOT_RPM_READY_GATE = false;
        committedTeleopVolley();
        Pickles2026Teleop.ENABLE_SHOOT_RPM_READY_GATE = rpmGate;
        rpmReadyGate();
        System.out.println("Passed " + checks + " unified shot-table and feed integration checks.");
    }

    private static void lowerLocalRpmTrial() throws Exception {
        boolean side=ShotTable.ENABLE_SIDE_RPM_CURVES;ShotTable.ENABLE_SIDE_RPM_CURVES=true;
        for(ShotTable.RpmPoint[] rows:new ShotTable.RpmPoint[][]{ShotTable.LOWER_RPM_POINTS,ShotTable.UPPER_RPM_POINTS}) {
            double peak=Double.NEGATIVE_INFINITY;
            for(ShotTable.RpmPoint row:rows) {
                check("distance curve valleys no deeper than 10 RPM",row.flywheelRpm>=peak-10.000001);
                peak=Math.max(peak,row.flywheelRpm);
            }
        }
        for(double[] p:new double[][]{{62.665,8.035,10},{65.665,8.035,5},{68.665,8.035,0},
                {92.9981,14.6821,50},{95.9981,14.6821,25},{98.9981,14.6821,0},
                {62.665,135.965,0},{92.9981,129.3179,0}}) {
            ShotTable.ENABLE_LOWER_LOCAL_RPM_TRIMS=false;Object before=shot(p[0],p[1]);
            ShotTable.ENABLE_LOWER_LOCAL_RPM_TRIMS=true;Object after=shot(p[0],p[1]);
            close("lower local RPM blends into actual TeleOp",value(before,"rpm")+p[2],value(after,"rpm"));
            close("lower local automatic reference matches",value(before,"automaticMapRpm")+p[2],value(after,"automaticMapRpm"));
            close("lower local RPM keeps aimX",value(before,"aimX"),value(after,"aimX"));
            close("lower local RPM keeps aimY",value(before,"aimY"),value(after,"aimY"));
        }
        close("center net +40 from old 2992.317 map",3032.317337487,value(shot(62.665,8.035),"automaticMapRpm"));
        close("right net +50 from old 3053.647 map",3103.647206010148,value(shot(92.9981,14.6821),"automaticMapRpm"));
        ShotTable.ENABLE_SIDE_RPM_CURVES=side;
    }

    private static void upperCenterLocalAimTrial() throws Exception {
        boolean saved=org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.UPPER_CENTER_LOCAL_AIM_ENABLED;
        check("recent aim trial defaults rolled back",!saved);
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENABLED=true;
        for(double[] p:new double[][]{{61.8726,133.7787,.5},{64.8726,133.7787,.25},
                {61.8726,130.7787,.25},{67.8726,133.7787,0},{61.8726,10.2213,0}}) {
            org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.UPPER_CENTER_LOCAL_AIM_ENABLED=false;
            Object before=shot(p[0],p[1]);
            org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.UPPER_CENTER_LOCAL_AIM_ENABLED=true;
            Object after=shot(p[0],p[1]);
            close("upper center addition reaches TeleOp",value(before,"aimX")+p[2],value(after,"aimX"));
            close("upper center reference matches",value(before,"automaticMapAimX")+p[2],value(after,"automaticMapAimX"));
            close("upper center keeps RPM",value(before,"rpm"),value(after,"rpm"));
            close("upper center keeps target Y",value(before,"aimY"),value(after,"aimY"));
        }
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.UPPER_CENTER_LOCAL_AIM_ENABLED=saved;
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENABLED=false;
    }

    private static void lowerRightLocalAimTrial() throws Exception {
        boolean saved=org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.LOWER_RIGHT_LOCAL_AIM_ENABLED;
        check("recent aim trial defaults rolled back",!saved);
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENABLED=true;
        for(double[] p:new double[][]{{94.8,15.315,.5},{86.937,10.965,.5},
                {97.8,15.315,.25},{83.937,10.965,.25},{100.8,15.315,0},
                {80.937,10.965,0},{94.8,128.685,1},{86.937,133.035,1},{97.8,128.685,.5},{83.937,133.035,.5},{100.8,128.685,0},{94.8,72,0}}) {
            org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.LOWER_RIGHT_LOCAL_AIM_ENABLED=false;
            Object before=shot(p[0],p[1]);
            org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.LOWER_RIGHT_LOCAL_AIM_ENABLED=true;
            Object after=shot(p[0],p[1]);
            close("lower-right addition reaches actual TeleOp",value(before,"aimX")+p[2],value(after,"aimX"));
            close("lower-right reference matches",value(before,"automaticMapAimX")+p[2],value(after,"automaticMapAimX"));
            close("lower-right keeps RPM",value(before,"rpm"),value(after,"rpm"));
            close("lower-right keeps target Y",value(before,"aimY"),value(after,"aimY"));
        }
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.LOWER_RIGHT_LOCAL_AIM_ENABLED=saved;
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENABLED=false;
    }

    private static void lowerLocalAimTrial() throws Exception {
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENABLED=true;
        for(double[] p:new double[][]{{14.96,5.4083,-1},{17.96,5.4083,-.5},{14.96,8.4083,-.5},
                {20.96,5.4083,0},{21.5,5.4083,0},{14.96,138.5917,0}}) {
            org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.LOWER_LOCAL_AIM_ENABLED=false;
            Object before=shot(p[0],p[1]);
            org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.LOWER_LOCAL_AIM_ENABLED=true;
            Object after=shot(p[0],p[1]);
            close("smooth lower aim addition",value(before,"aimX")+p[2],value(after,"aimX"));
            close("lower aim reference updated",value(before,"automaticMapAimX")+p[2],value(after,"automaticMapAimX"));
            close("lower aim keeps RPM",value(before,"rpm"),value(after,"rpm"));
            close("lower aim keeps Y",value(before,"aimY"),value(after,"aimY"));
        }
        double oldX=ShotTable.TUNING_TARGET_X;ShotTable.TUNING_MODE=true;ShotTable.TUNING_TARGET_X=61;
        close("manual aim bypasses local patch",61,value(shot(14.96,5.4083),"aimX"));
        ShotTable.TUNING_MODE=false;ShotTable.TUNING_TARGET_X=oldX;ShotTable.resetTuningOverrides();
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENABLED=false;
    }

    private static void upperLocalAimTrial() throws Exception {
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENABLED=true;
        for(double[] p:new double[][]{{26.612,135.3118,-1},{29.612,135.3118,-.5},{26.612,138.3118,-.5},
                {32.612,135.3118,0},{33.5,135.3118,0},{26.612,8.6882,0}}) {
            org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.UPPER_LOCAL_AIM_ENABLED=false;
            Object before=shot(p[0],p[1]);
            org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.UPPER_LOCAL_AIM_ENABLED=true;
            Object after=shot(p[0],p[1]);
            close("smooth upper aim addition",value(before,"aimX")+p[2],value(after,"aimX"));
            close("upper aim reference updated",value(before,"automaticMapAimX")+p[2],value(after,"automaticMapAimX"));
            close("upper aim keeps RPM",value(before,"rpm"),value(after,"rpm"));
            close("upper aim keeps Y",value(before,"aimY"),value(after,"aimY"));
        }
        double oldX=ShotTable.TUNING_TARGET_X;ShotTable.TUNING_MODE=true;ShotTable.TUNING_TARGET_X=61;
        close("manual aim bypasses upper patch",61,value(shot(26.612,135.3118),"aimX"));
        ShotTable.TUNING_MODE=false;ShotTable.TUNING_TARGET_X=oldX;ShotTable.resetTuningOverrides();
        org.firstinspires.ftc.teamcode.subsystems.shot.PositionAimTable2026.ENABLED=false;
    }

    private static void upperLeftLocalRpmTrial() throws Exception {
        for(double[] p:new double[][]{{17.989,131.58,50},{20.989,131.58,25},{17.989,134.58,25},
                {23.989,131.58,0},{24.5,131.58,0},{17.989,12.42,0},{37.5898,131.7383,0}}) {
            ShotTable.ENABLE_UPPER_LEFT_LOCAL_RPM_TRIM=false;Object before=shot(p[0],p[1]);
            ShotTable.ENABLE_UPPER_LEFT_LOCAL_RPM_TRIM=true;Object after=shot(p[0],p[1]);
            close("smooth upper-left RPM addition",value(before,"rpm")+p[2],value(after,"rpm"));
            close("upper-left RPM reference",value(before,"automaticMapRpm")+p[2],value(after,"automaticMapRpm"));
            close("upper-left RPM keeps aimX",value(before,"aimX"),value(after,"aimX"));
            close("upper-left RPM keeps aimY",value(before,"aimY"),value(after,"aimY"));
        }
        check("old negative pocket removed",ShotTable.lookupPositionRpmTrim(19.57851379875123,129.38525582861712)>0);
        double oldRpm=ShotTable.TUNING_FLYWHEEL_RPM;
        ShotTable.TUNING_MODE=true;ShotTable.TUNING_FLYWHEEL_RPM=3100;
        close("manual ignores upper-left addition",3100,value(shot(17.989,131.58),"rpm"));
        ShotTable.TUNING_MODE=false;ShotTable.TUNING_FLYWHEEL_RPM=oldRpm;ShotTable.resetTuningOverrides();
    }

    private static void upperLocalRpmTrial() throws Exception {
        for(double[] p:new double[][]{{37.5898,131.7383,50},{40.5898,131.7383,25},
                {37.5898,134.7383,25},{43.5898,131.7383,0},{44,131.7383,0},{37.5898,12.2617,0}}) {
            ShotTable.ENABLE_UPPER_LOCAL_RPM_TRIM=false;Object before=shot(p[0],p[1]);
            ShotTable.ENABLE_UPPER_LOCAL_RPM_TRIM=true;Object after=shot(p[0],p[1]);
            close("smooth upper RPM addition",value(before,"rpm")+p[2],value(after,"rpm"));
            close("upper RPM reference addition",value(before,"automaticMapRpm")+p[2],value(after,"automaticMapRpm"));
            close("upper RPM keeps aimX",value(before,"aimX"),value(after,"aimX"));
            close("upper RPM keeps aimY",value(before,"aimY"),value(after,"aimY"));
        }
        double oldRpm=ShotTable.TUNING_FLYWHEEL_RPM;
        ShotTable.TUNING_MODE=true;ShotTable.TUNING_FLYWHEEL_RPM=3100;
        close("manual RPM remains final",3100,value(shot(37.5898,131.7383),"rpm"));
        ShotTable.TUNING_MODE=false;ShotTable.TUNING_FLYWHEEL_RPM=oldRpm;ShotTable.resetTuningOverrides();
    }

    private static void elapsedAimTrial() throws Exception {
        Method timed=Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings",Pose.class,double.class);
        timed.setAccessible(true);
        for(double y:new double[]{10,134}) {
            Pose pose=new Pose(60,y,0);
            ShotTable.TELEOP_MAP_AIM_X_OFFSET_INCHES=0;
            ShotTable.ENABLE_ELAPSED_AIM_X_OFFSET=false;
            Object baseline=timed.invoke(null,pose,0.0);
            ShotTable.TELEOP_MAP_AIM_X_OFFSET_INCHES=-.5;
            ShotTable.ENABLE_ELAPSED_AIM_X_OFFSET=true;
            for(double[] t:new double[][]{{-1,-.5},{0,-.5},{30,-2.375},{60,-4.25},{90,-6.125},{120,-8},{180,-8}}) {
                Object shifted=timed.invoke(null,pose,t[0]);
                close("elapsed aim ramp",value(baseline,"aimX")+t[1],value(shifted,"aimX"));
                close("elapsed aim reference",value(baseline,"automaticMapAimX")+t[1],value(shifted,"automaticMapAimX"));
                close("elapsed aim keeps RPM",value(baseline,"rpm"),value(shifted,"rpm"));
                close("elapsed aim keeps Y",value(baseline,"aimY"),value(shifted,"aimY"));
            }
        }
        double oldX=ShotTable.TUNING_TARGET_X;
        ShotTable.TUNING_MODE=true;ShotTable.TUNING_TARGET_X=61;
        close("manual aim remains final",61,value(timed.invoke(null,new Pose(60,10,0),120.0),"aimX"));
        ShotTable.TUNING_MODE=false;ShotTable.TUNING_TARGET_X=oldX;ShotTable.resetTuningOverrides();
        double ramp=ShotTable.ELAPSED_AIM_RAMP_SECONDS;
        ShotTable.ELAPSED_AIM_RAMP_SECONDS=0;
        try {ShotTable.validateConfiguration();throw new AssertionError("invalid elapsed ramp accepted");}
        catch(IllegalArgumentException expected) {checks++;}
        finally {ShotTable.ELAPSED_AIM_RAMP_SECONDS=ramp;}
        Pickles2026Teleop teleop=new Pickles2026Teleop();
        Method clock=Pickles2026Teleop.class.getDeclaredMethod("teleopAimElapsedSeconds");clock.setAccessible(true);
        close("timer idle before Play",0,(Double)clock.invoke(teleop));
        Field start=Pickles2026Teleop.class.getDeclaredField("teleopAimStartedNanos");start.setAccessible(true);
        start.setLong(teleop,System.nanoTime()-60_000_000_000L);
        check("timer uses elapsed Play time",(Double)clock.invoke(teleop)>=60);
        start.setLong(teleop,0);close("timer reset",0,(Double)clock.invoke(teleop));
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
        close("tuning retains automatic RPM reference", ShotTable.lookupDistance(distance).flywheelRpm, value(tuning,"automaticMapRpm"));
        close("tuning retains automatic aim reference", ShotTable.lookupAimX(50,20).targetX, value(tuning,"automaticMapAimX"));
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
        close("default caller retains shared gate delay", ShotSequenceController2026.GATE_OPEN_DELAY_SECONDS, sequence.getActiveGateOpenDelaySeconds());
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
        ShotTable.ENABLE_SINGLE_BALL_FEEDER_OVERRIDE=false;
        close("untrusted count cannot change feeder",mapped.feeder,((ShotFeedPowers)select.invoke(teleop,settings)).feeder);
        ShotTable.ENABLE_SINGLE_BALL_FEEDER_OVERRIDE=true; // Explicit opt-in preserves the legacy mode.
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
        ShotTable.ENABLE_SINGLE_BALL_FEEDER_OVERRIDE=false;
        intake.stopAll();
    }

    private static void aimingPermission() throws Exception {
        Method gate = Pickles2026Teleop.class.getDeclaredMethod("shootingAimAllowsFeed", boolean.class, double.class);
        gate.setAccessible(true);
        Pickles2026Teleop.SHOOT_AIM_TOLERANCE_DEGREES = 6;
        for (double error : new double[]{-6, 0, 6})
            check("reachable aim inside tolerance " + error, (boolean) gate.invoke(null, true, error));
        for (double error : new double[]{-6.01, 6.01, 180, Double.NaN, Double.POSITIVE_INFINITY})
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
        Pickles2026Teleop.SHOOT_AIM_TOLERANCE_DEGREES = 6;
        ShotSequenceController2026 sequence = new ShotSequenceController2026();
        sequence.reset();
        ShotFeedPowers feed = new ShotFeedPowers(.4, .5, .3);
        // Before actual feeding, permission-filtered RT cancels gate preparation on aim loss.
        sequence.update((boolean) gate.invoke(null, true, 0), feed);
        check("aligned held trigger starts", sequence.isActive());
        boolean allowed = (boolean) gate.invoke(null, true, 20);
        if (!allowed) sequence.cancel();
        sequence.update(allowed, feed); intake.periodic();
        check("aim loss before feeding cancels gate preparation", !sequence.isActive());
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

    private static void fixedAutonomousPreload() {
        fixtures();
        org.firstinspires.ftc.teamcode.subsystems.AutonomousShooterRpm2026 selector =
                new org.firstinspires.ftc.teamcode.subsystems.AutonomousShooterRpm2026();
        double fixed = org.firstinspires.ftc.teamcode.pedroPathing.CloseShootingAloneWithTurret.SHOT_1_PRELOAD_RPM;
        boolean override = org.firstinspires.ftc.teamcode.pedroPathing.CloseShootingAloneWithTurret.USE_FIRST_SHOT_LOW_RPM_OVERRIDE;
        selector.reset(fixed, override);
        selector.start(fixed, false, true, new Pose(54.178, 8.75, 0), override);
        selector.update(false, true, new Pose(100, 120, 0));
        close("preload ignores live distance map while driving", fixed,
                org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm());
        selector.holdVolleyRpm();
        ShotTable.SHOTS = new Shot[]{new Shot(40, 3500, .4, .5, .3)};
        selector.update(false, true, new Pose(35, 120, 0));
        close("preload remains fixed through volley/map edits", fixed,
                org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm());
        selector.releaseVolleyRpm(); selector.finishFirstVolley();
        selector.update(false, true, new Pose(35, 120, 0));
        close("later volleys retain their selected map behavior", 3500,
                org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm());
        org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026.INSTANCE.stop();
    }

    private static void chassisMotionGate() throws Exception {
        double priorTranslation = Pickles2026Teleop.MAX_SHOOT_TRANSLATION_IPS;
        double priorRotation = Pickles2026Teleop.MAX_SHOOT_ROTATION_DEGREES_PER_SECOND;
        double priorSettle = Pickles2026Teleop.SHOOT_MOTION_SETTLE_SECONDS;
        Pickles2026Teleop teleop = new Pickles2026Teleop();
        Method gate = Pickles2026Teleop.class.getDeclaredMethod("shootingMotionAllowsFeed",
                double.class, double.class, double.class, long.class);
        gate.setAccessible(true);
        Pickles2026Teleop.MAX_SHOOT_TRANSLATION_IPS = 3;
        Pickles2026Teleop.MAX_SHOOT_ROTATION_DEGREES_PER_SECOND = 10;
        Pickles2026Teleop.SHOOT_MOTION_SETTLE_SECONDS = .1;
        check("first stationary sample waits", !(boolean)gate.invoke(teleop, 0., 0., 0., 1_000_000_000L));
        check("brief pause is insufficient", !(boolean)gate.invoke(teleop, 0., 0., 0., 1_090_000_000L));
        check("slow creep allowed after settle", (boolean)gate.invoke(teleop, 3., 0., Math.toRadians(10), 1_110_000_000L));
        check("diagonal speed uses magnitude", !(boolean)gate.invoke(teleop, 2.2, 2.2, 0., 1_120_000_000L));
        check("motion spike resets settle", !(boolean)gate.invoke(teleop, 0., 0., 0., 1_130_000_000L));
        check("full settle after motion returns permission", (boolean)gate.invoke(teleop, 0., 0., 0., 1_240_000_000L));
        check("fast rotation blocks stationary translation", !(boolean)gate.invoke(teleop, 0., 0., Math.toRadians(-11), 1_250_000_000L));
        check("invalid velocity blocks", !(boolean)gate.invoke(teleop, Double.NaN, 0., 0., 1_260_000_000L));
        check("invalid yaw blocks", !(boolean)gate.invoke(teleop, 0., 0., Double.NaN, 1_270_000_000L));
        gate.invoke(teleop, 0., 0., 0., 2_000_000_000L);
        check("backwards time cannot satisfy settle", !(boolean)gate.invoke(teleop, 0., 0., 0., 1_000_000_000L));
        ShotSequenceController2026 shots = new ShotSequenceController2026(); shots.reset();
        shots.update((boolean)gate.invoke(teleop, 0., 0., 0., 1_200_000_000L));
        check("settled held request starts feed sequence", shots.isActive());
        boolean allowed = (boolean)gate.invoke(teleop, 20., 0., 0., 1_210_000_000L);
        if (!allowed) shots.cancel();
        shots.update(allowed);
        check("moving before feeding cancels gate preparation", !shots.isActive() && !intake.isFeedingToShooter());
        shots.update((boolean)gate.invoke(teleop, 0., 0., 0., 1_220_000_000L));
        shots.update((boolean)gate.invoke(teleop, 0., 0., 0., 1_330_000_000L));
        check("held request resumes after slowing and settling", shots.isActive() && shots.getSequenceCount() == 2);
        shots.cancel();
        Pickles2026Teleop.MAX_SHOOT_TRANSLATION_IPS = -1;
        Method validate = Pickles2026Teleop.class.getDeclaredMethod("validateShootingFeedbackSettings");
        validate.setAccessible(true);
        boolean rejected = false;
        try { validate.invoke(null); }
        catch (java.lang.reflect.InvocationTargetException expected) {
            rejected = expected.getCause() instanceof IllegalArgumentException;
        }
        check("invalid motion limit fails Init", rejected);
        check("invalid live limit blocks feed", !(boolean)gate.invoke(teleop, 0., 0., 0., 2_000_000_000L));
        Pickles2026Teleop.MAX_SHOOT_TRANSLATION_IPS = priorTranslation;
        Pickles2026Teleop.MAX_SHOOT_ROTATION_DEGREES_PER_SECOND = priorRotation;
        Pickles2026Teleop.SHOOT_MOTION_SETTLE_SECONDS = priorSettle;
        check("new motion profile allows first within-limit sample", (boolean)gate.invoke(teleop, 12., 0., Math.toRadians(15), 3_000_000_000L));
        check("new motion profile still blocks fast travel", !(boolean)gate.invoke(teleop, 12.1, 0., 0., 3_010_000_000L));
        check("new motion profile still blocks fast yaw", !(boolean)gate.invoke(teleop, 0., 0., Math.toRadians(15.1), 3_020_000_000L));
        check("slowing below limits needs no extra settle", (boolean)gate.invoke(teleop, 5., 0., 0., 3_030_000_000L));
    }

    private static void waitingForShotPermission() throws Exception {
        intake.stopAll(); intake.intakeForward(); intake.periodic();
        double[] collecting = velocities.clone();
        intake.setWaitingForShotPermission(true); intake.periodic();
        check("permission wait stops all collection motors", velocities[0] == 0 && velocities[1] == 0 && velocities[2] == 0);
        close("permission wait keeps gate closed", IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION, gatePosition);
        intake.setWaitingForShotPermission(false); intake.periodic();
        for (int i = 0; i < 3; i++) close("release resumes selected collection motor " + i, collecting[i], velocities[i]);
        intake.setWaitingForShotPermission(true);
        ShotSequenceController2026 sequence = new ShotSequenceController2026(); sequence.reset();
        sequence.update(false, new ShotFeedPowers(.4, .5, .3));
        check("no feeding while permission is withheld", !sequence.isActive());
        sequence.update(true, new ShotFeedPowers(.4, .5, .3));
        intake.setWaitingForShotPermission(false); intake.periodic();
        check("permission restores gate preparation", sequence.isWaitingForGate());
        close("preparation opens gate after wait", IntakeWithSensorsSubsystem2026.GATE_OPEN_POSITION, gatePosition);
        put(intake, "shotGateCommandNanos", System.nanoTime() - 200_000_000L);
        sequence.update(true); intake.periodic();
        close("permission restores mapped feeding", .3, powers[2]);
        sequence.cancel(); sequence.update(false);
        intake.setWaitingForShotPermission(true); intake.periodic();
        close("lost permission recloses gate", IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION, gatePosition);
        intake.setJamReversing(true); intake.periodic();
        check("reverse retains priority over collection pause", velocities[0] < 0 && velocities[1] < 0 && velocities[2] < 0);
        close("reverse keeps gate closed", IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION, gatePosition);
        intake.setJamReversing(false);
        intake.stopAll(); intake.setWaitingForShotPermission(false); intake.periodic();
        check("releasing wait cannot restart a stopped intake", velocities[0] == 0 && velocities[1] == 0 && velocities[2] == 0);
        check("Stop clears stale wait state", !intake.isWaitingForShotPermission());
    }

    private static void committedTeleopVolley() throws Exception {
        Pickles2026Teleop teleop = new Pickles2026Teleop();
        ShotSequenceController2026 shots = (ShotSequenceController2026)get(teleop,"shotSequence");
        Method permission = Pickles2026Teleop.class.getDeclaredMethod("updateShotPermission",
                boolean.class,boolean.class,boolean.class,ShotFeedPowers.class);
        permission.setAccessible(true);
        ShotFeedPowers feed = new ShotFeedPowers(.4,.5,.3);
        shots.reset();intake.stopAll();
        permission.invoke(teleop,false,true,false,feed);intake.periodic();
        check("blocked initial RT cannot start volley",!shots.isActive() && intake.isWaitingForShotPermission());
        close("blocked initial RT keeps gate closed",IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION,gatePosition);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("initial permission begins gate preparation",shots.isWaitingForGate());
        close("actual TeleOp uses shorter gate delay", .05, shots.getActiveGateOpenDelaySeconds());
        Pickles2026Teleop.SHOOT_GATE_OPEN_DELAY_SECONDS=.08;
        permission.invoke(teleop,true,true,false,feed);
        close("active gate delay ignores live edit", .05, shots.getActiveGateOpenDelaySeconds());
        Pickles2026Teleop.SHOOT_GATE_OPEN_DELAY_SECONDS=.05;
        permission.invoke(teleop,false,true,false,feed);intake.periodic();
        check("lost permission during preparation still cancels",!shots.isActive() && intake.isWaitingForShotPermission());

        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        put(intake,"shotGateCommandNanos",System.nanoTime()-200_000_000L);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("feeding commits after initial permission",shots.isActive() && shots.getFeedStartNanos()!=0 && intake.isFeedingToShooter());
        long began=shots.getFeedStartNanos();int count=shots.getSequenceCount();
        Pickles2026Teleop.ENABLE_FIRST_BALL_SETTLE=true; // Active feeding must bypass the new entry gate.
        check("spatial permission loss cannot interrupt committed feed",(boolean)permission.invoke(teleop,false,true,false,feed));
        intake.periodic();
        check("motion range or aim loss preserves original sequence",shots.isActive() && shots.getFeedStartNanos()==began && shots.getSequenceCount()==count);
        check("collection pause cannot stop committed feed",!intake.isWaitingForShotPermission() && intake.isFeedingToShooter());
        close("committed gate stays open",IntakeWithSensorsSubsystem2026.GATE_OPEN_POSITION,gatePosition);
        close("committed feeder keeps captured power",.3,powers[2]);
        permission.invoke(teleop,false,false,false,feed);intake.periodic();
        check("trigger release still lets committed volley finish",shots.isActive() && intake.isFeedingToShooter());

        put(shots,"feedStartNanos",System.nanoTime()-2_000_000_000L);
        permission.invoke(teleop,false,true,false,feed);intake.periodic();
        check("committed volley still respects feed timer",!shots.isActive() && shots.getEndReason().equals("FEED_TIMER_COMPLETE"));
        close("timed completion closes gate",IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION,gatePosition);
        check("held RT waits for next permission after completion",intake.isWaitingForShotPermission());
        permission.invoke(teleop,false,true,false,feed);
        check("held RT cannot restart while conditions remain blocked",!shots.isActive());
        Pickles2026Teleop.ENABLE_FIRST_BALL_SETTLE=false;
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("approved held RT restarts when permission returns",shots.isActive() && shots.getSequenceCount()==count+1);
        put(intake,"shotGateCommandNanos",System.nanoTime()-200_000_000L);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        permission.invoke(teleop,true,true,true,feed);intake.periodic();
        check("explicit X cancels committed volley",!shots.isActive() && !intake.isFeedingToShooter());
        close("X closes committed gate",IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION,gatePosition);

        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        put(intake,"shotGateCommandNanos",System.nanoTime()-200_000_000L);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        intake.setJamReversing(true);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("reverse cancels committed volley",!shots.isActive() && !intake.isFeedingToShooter());
        close("reverse closes committed gate",IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION,gatePosition);
        check("reverse motors retain priority",velocities[0]<0 && velocities[1]<0 && velocities[2]<0);
        intake.setJamReversing(false);shots.reset();intake.stopAll();
    }

    private static void rpmReadyGate() throws Exception {
        check("RPM gate enabled for practice", Pickles2026Teleop.ENABLE_SHOOT_RPM_READY_GATE);
        Pickles2026Teleop teleop = new Pickles2026Teleop();
        Method gate = Pickles2026Teleop.class.getDeclaredMethod("shootingRpmAllowsFeed", long.class);
        gate.setAccessible(true);
        org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026 shooter =
                org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem2026.INSTANCE;
        shooter.stop();
        check("stopped shooter blocks initial feed", !(Boolean)gate.invoke(teleop,1_000_000_000L));
        shooter.spinUp(3000);
        put(shooter,"lastMeasuredFlywheelRpm",3000.0);put(shooter,"lastTimestampNanos",1_000_000_000L);
        check("first good sample starts dwell", !(Boolean)gate.invoke(teleop,1_000_000_000L));
        check("frozen sample cannot satisfy dwell", !(Boolean)gate.invoke(teleop,1_110_000_000L));
        put(shooter,"lastTimestampNanos",1_025_000_000L);
        check("short dwell still waits", !(Boolean)gate.invoke(teleop,1_025_000_000L));
        put(shooter,"lastTimestampNanos",1_110_000_000L);
        check("fresh stable RPM permits feed", (Boolean)gate.invoke(teleop,1_110_000_000L));
        put(shooter,"lastMeasuredFlywheelRpm",3110.0);put(shooter,"lastTimestampNanos",1_120_000_000L);
        check("borderline encoder step retains qualified readiness", (Boolean)gate.invoke(teleop,1_120_000_000L));
        put(shooter,"lastMeasuredFlywheelRpm",3151.0);put(shooter,"lastTimestampNanos",1_130_000_000L);
        check("outside retention resets readiness", !(Boolean)gate.invoke(teleop,1_130_000_000L));
        put(shooter,"lastMeasuredFlywheelRpm",3110.0);put(shooter,"lastTimestampNanos",1_140_000_000L);
        check("retention cannot earn initial readiness", !(Boolean)gate.invoke(teleop,1_140_000_000L));
        put(shooter,"lastMeasuredFlywheelRpm",3090.0);put(shooter,"lastTimestampNanos",1_150_000_000L);
        check("tight band starts new qualification", !(Boolean)gate.invoke(teleop,1_150_000_000L));
        put(shooter,"lastMeasuredFlywheelRpm",3136.0);put(shooter,"lastTimestampNanos",1_210_000_000L);
        check("one quantized step cannot repeatedly restart dwell", (Boolean)gate.invoke(teleop,1_210_000_000L));
        put(shooter,"lastMeasuredFlywheelRpm",3136.0);put(shooter,"lastTimestampNanos",1_400_000_000L);
        check("sample gap cannot earn wider-band entry", !(Boolean)gate.invoke(teleop,1_400_000_000L));
        put(shooter,"lastMeasuredFlywheelRpm",3000.0);put(shooter,"lastTimestampNanos",1_410_000_000L);
        gate.invoke(teleop,1_410_000_000L);
        shooter.spinUp(3140);put(shooter,"lastTimestampNanos",1_470_000_000L);
        check("large target change requires tight-band reentry", !(Boolean)gate.invoke(teleop,1_470_000_000L));
        shooter.spinUp(3000);put(shooter,"lastMeasuredFlywheelRpm",3000.0);
        put(shooter,"lastTimestampNanos",1_480_000_000L);gate.invoke(teleop,1_480_000_000L);
        put(shooter,"lastMeasuredFlywheelRpm",3136.0);
        put(shooter,"lastTimestampNanos",1_540_000_000L);
        Pickles2026Teleop.ENABLE_SHOOT_RPM_HYSTERESIS=false;
        check("hysteresis rollback restores tight entry", !(Boolean)gate.invoke(teleop,1_540_000_000L));
        Pickles2026Teleop.ENABLE_SHOOT_RPM_HYSTERESIS=true;
        put(shooter,"lastMeasuredFlywheelRpm",3000.0);
        check("stale sample blocks", !(Boolean)gate.invoke(teleop,1_900_000_000L));
        put(shooter,"lastMeasuredFlywheelRpm",Double.NaN);put(shooter,"lastTimestampNanos",1_910_000_000L);
        check("invalid RPM blocks", !(Boolean)gate.invoke(teleop,1_910_000_000L));

        ShotSequenceController2026 shots = (ShotSequenceController2026)get(teleop,"shotSequence");
        Method permission = Pickles2026Teleop.class.getDeclaredMethod("updateShotPermission",
                boolean.class,boolean.class,boolean.class,ShotFeedPowers.class);permission.setAccessible(true);
        ShotFeedPowers feed = new ShotFeedPowers(.4,.5,.3);shots.reset();intake.stopAll();
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("held RT waits on bad RPM", !shots.isActive() && intake.isWaitingForShotPermission());
        check("actual TeleOp wait requests overspeed rundown",(Boolean)get(shooter,"preShotRundownRequested"));
        long now = System.nanoTime();
        put(shooter,"lastMeasuredFlywheelRpm",3000.0);put(shooter,"lastTimestampNanos",now);
        put(teleop,"rpmReadySinceNanos",now-120_000_000L);put(teleop,"rpmReadyPreviousSampleNanos",now-60_000_000L);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("same held RT starts when RPM returns", shots.isWaitingForGate());
        put(shooter,"lastMeasuredFlywheelRpm",3110.0);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("preparation retains RPM within wider band",shots.isWaitingForGate());
        put(shooter,"lastMeasuredFlywheelRpm",3151.0);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("preparation cancels outside wider band",!shots.isActive());
        check("preparation cancellation logs reason",get(teleop,"rpmGateReason").equals("PREPARATION_OUTSIDE_RPM_BAND"));
        put(shooter,"lastMeasuredFlywheelRpm",3110.0);
        permission.invoke(teleop,true,true,false,feed);
        check("cancelled preparation cannot reenter on retention band",!shots.isActive());
        now=System.nanoTime();
        put(shooter,"lastMeasuredFlywheelRpm",3000.0);put(shooter,"lastTimestampNanos",now);
        put(teleop,"rpmReadySinceNanos",now-120_000_000L);put(teleop,"rpmReadyPreviousSampleNanos",now-60_000_000L);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        put(intake,"shotGateCommandNanos",System.nanoTime()-200_000_000L);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("ready initial feed commits", shots.getFeedStartNanos()!=0 && intake.isFeedingToShooter());
        permission.invoke(teleop,true,true,false,feed);
        check("committed feed withdraws pre-shot request",!(Boolean)get(shooter,"preShotRundownRequested"));
        Method updateHeld = Pickles2026Teleop.class.getDeclaredMethod("updateShooterForCurrentVolley",double.class);
        updateHeld.setAccessible(true);
        updateHeld.invoke(teleop,3300.0);
        close("pose/compensation changes cannot retarget active feed",3000,shooter.getTargetFlywheelRpm());
        check("hold is logged as active",(Boolean)get(teleop,"shotRpmHeld"));
        put(shooter,"lastMeasuredFlywheelRpm",2700.0);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        check("RPM dip cannot cancel committed volley", shots.isActive() && intake.isFeedingToShooter());
        updateHeld.invoke(teleop,3400.0);
        close("readiness reset cannot clear active RPM hold",3000,shooter.getTargetFlywheelRpm());
        permission.invoke(teleop,true,true,true,feed);intake.periodic();
        check("X still cancels despite committed RPM policy", !shots.isActive());
        updateHeld.invoke(teleop,3200.0);
        close("cancel releases held RPM back to map",3200,shooter.getTargetFlywheelRpm());
        Pickles2026Teleop.ENABLE_SHOOT_RPM_READY_GATE=false;
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        updateHeld.invoke(teleop,3150.0);
        close("preparation keeps live RPM",3150,shooter.getTargetFlywheelRpm());
        put(intake,"shotGateCommandNanos",System.nanoTime()-200_000_000L);
        permission.invoke(teleop,true,true,false,feed);intake.periodic();
        updateHeld.invoke(teleop,3500.0);
        close("next volley captures its own feed-start target",3150,shooter.getTargetFlywheelRpm());
        put(shots,"feedStartNanos",System.nanoTime()-2_000_000_000L);
        permission.invoke(teleop,true,true,false,feed);
        updateHeld.invoke(teleop,3250.0);
        close("normal completion releases RPM hold",3250,shooter.getTargetFlywheelRpm());
        Pickles2026Teleop.ENABLE_SHOOT_RPM_READY_GATE=true;
        shots.reset();intake.stopAll();shooter.stop();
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
                (p,m,a)->{
                    if(m.getName().equals("setPosition")){gatePosition=(double)a[0];return null;}
                    if(m.getName().equals("getPosition"))return gatePosition;
                    throw new AssertionError(m.getName());
                }));
    }
    private static Object shot(double x,double y)throws Exception{return calculate.invoke(null,new Pose(x,y,0));}
    private static Object get(Object o,String name)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);return f.get(o);}
    private static double value(Object o,String name)throws Exception{return ((Number)get(o,name)).doubleValue();}
    private static void put(Object o,String name,Object value)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);f.set(o,value);}
    private static void rejects(String label,Runnable action){try{action.run();throw new AssertionError(label+" did not fail");}catch(IllegalArgumentException expected){checks++;}}
    private static void close(String label,double expected,double actual){check(label+": "+expected+" vs "+actual,Double.isFinite(actual)&&Math.abs(expected-actual)<1e-7);}
    private static void check(String label,boolean pass){checks++;if(!pass)throw new AssertionError(label);}
}

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import com.pedropathing.geometry.Pose;
import dev.nextftc.core.commands.Command;
import org.firstinspires.ftc.teamcode.logging.RobotLogging2026;
import org.firstinspires.ftc.teamcode.pedroPathing.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable.Shot;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable.AimPoint;

/** Shared calibration, explicit source selection, and actual autonomous volley capture. */
public final class AutonomousShotMap2026Test {
    private static int checks;
    private static final ShooterSubsystem2026 shooter = ShooterSubsystem2026.INSTANCE;
    public static void main(String[] args) throws Exception {
        Shot[] originalShots = ShotTable.SHOTS;
        AimPoint[] originalAim = ShotTable.AIM_POINTS;
        boolean enabled = ShotTable.ENABLED, tuning = ShotTable.TUNING_MODE, sideRpm = ShotTable.ENABLE_SIDE_RPM_CURVES;
        double trim = Pickles2026Teleop.SHOOTER_RPM_TRIM;
        double distanceBonus=ShotTable.DISTANCE_RPM_BONUS, additionalBonus=ShotTable.ADDITIONAL_RPM_BONUS;
        try {
            selectionAndSharedData();
            firstVolleyAndSourceSwitches();
            captureThroughDeparture();
            validationAndFallback();
            calibrationLogging();
        } finally {
            ShotTable.SHOTS = originalShots;
            ShotTable.AIM_POINTS = originalAim;
            ShotTable.ENABLED = enabled;
            ShotTable.ENABLE_SIDE_RPM_CURVES = sideRpm;
            ShotTable.TUNING_MODE = tuning;
            Pickles2026Teleop.SHOOTER_RPM_TRIM = trim;
            ShotTable.DISTANCE_RPM_BONUS=distanceBonus;ShotTable.ADDITIONAL_RPM_BONUS=additionalBonus;
            shooter.stop();
        }
        System.out.println("Passed " + checks + " autonomous shot-map checks.");
    }

    private static void rows() {
        ShotTable.SHOTS = new Shot[]{new Shot(40, 3000, .3, .4, .5), new Shot(60, 3400, .5, .6, .7)};
        ShotTable.AIM_POINTS = new AimPoint[]{new AimPoint(20, 61), new AimPoint(60, 58)};
        ShotTable.ENABLED = true;
        ShotTable.DISTANCE_RPM_BONUS=ShotTable.ADDITIONAL_RPM_BONUS=0; // Isolate synthetic base interpolation.
        ShotTable.ENABLE_SIDE_RPM_CURVES = false; // Synthetic shared-map fixture; side selection is verified separately.
        ShotTable.TUNING_MODE = false;
        Pickles2026Teleop.SHOOTER_RPM_TRIM = 0;
    }
    private static Pose atDistance(double distance) {
        return new Pose(Pickles2026Teleop.FLOWER_CENTER_X,
                Pickles2026Teleop.RPM_REFERENCE_Y_BELOW - distance, 0);
    }

    private static void selectionAndSharedData() throws Exception {
        rows();
        AutonomousShooterRpm2026 rpm = new AutonomousShooterRpm2026();
        rpm.reset(2800);
        check("Init reset never enables shooter", !shooter.isEnabled());
        rpm.start(2800, false, false, atDistance(40));
        close("fixed stays fixed even with TeleOp map enabled", 2800, shooter.getTargetFlywheelRpm());
        rpm.update(true, false, atDistance(40));
        close("regression option stays regression", Pickles2026Teleop.regressionFlywheelRpm(
                atDistance(40).getX(), atDistance(40).getY()), shooter.getTargetFlywheelRpm());
        rpm.update(true, true, atDistance(40));
        close("exact node uses its recorded RPM", 3000, shooter.getTargetFlywheelRpm());
        close("map captures intake power", .3, rpm.getVolleyFeedPowers().intake);
        close("map captures transfer power", .4, rpm.getVolleyFeedPowers().transfer);
        close("map captures feeder power", .5, rpm.getVolleyFeedPowers().feeder);
        check("source visible in logs/telemetry", rpm.getMode(true, true, atDistance(40)).equals("SHOT MAP"));
        rpm.update(false, true, atDistance(50));
        close("same interpolation between nodes", 3200, shooter.getTargetFlywheelRpm());
        close("feed interpolates with RPM", .6, rpm.getVolleyFeedPowers().feeder);

        Method teleop = Pickles2026Teleop.class.getDeclaredMethod("calculateShotSettings", Pose.class);
        teleop.setAccessible(true);
        Object shot = teleop.invoke(null, atDistance(50));
        Field baseRpm = shot.getClass().getDeclaredField("baseRpm");baseRpm.setAccessible(true);
        close("TeleOp shared-map mode and autonomous select same RPM", baseRpm.getDouble(shot), shooter.getTargetFlywheelRpm());
        close("same aim-X map", 58, AutonomousShooterRpm2026.shotMapAimX(atDistance(50)));
        Pose far = new Pose(Pickles2026Teleop.FLOWER_CENTER_X,
                Pickles2026Teleop.RPM_REFERENCE_Y_ABOVE + 50, 0);
        close("same distance on far side selects same map row", 3200, rpm.selectedRpm(false, true, far));
        close("far hive uses far Y", Pickles2026Teleop.SHOOT_TARGET_Y_ABOVE_SPLIT,
                AutonomousShooterRpm2026.shotMapAimY(far));
        close("near hive uses near Y", Pickles2026Teleop.SHOOT_TARGET_Y,
                AutonomousShooterRpm2026.shotMapAimY(atDistance(40)));

        ShotTable.ENABLED = false; // Autonomous has its own enable switch.
        ShotTable.TUNING_MODE = true;
        Pickles2026Teleop.SHOOTER_RPM_TRIM = 500;
        rpm.update(false, true, atDistance(40));
        close("TeleOp enable/tuning/driver trim cannot alter autonomous map RPM", 3000,
                shooter.getTargetFlywheelRpm());
        close("manual tuning aim cannot leak into autonomous", 58,
                AutonomousShooterRpm2026.shotMapAimX(atDistance(40)));
        ShotTable.SHOTS = new Shot[]{new Shot(40, 3015, .31, .41, .51)};
        rpm.update(false, true, atDistance(40));
        close("edits to shared table immediately reach autonomous", 3015, shooter.getTargetFlywheelRpm());
    }

    private static void firstVolleyAndSourceSwitches() {
        rows();AutonomousShooterRpm2026 rpm = new AutonomousShooterRpm2026();
        rpm.reset(2800, true);
        rpm.start(2800, true, true, atDistance(40), true);
        close("first override wins over map and regression", 2800, shooter.getTargetFlywheelRpm());
        close("RPM override retains mapped feed profile", .5, rpm.getVolleyFeedPowers().feeder);
        check("first override explicitly shown", rpm.getMode(true, true, atDistance(40)).contains("FIRST VOLLEY"));
        rpm.holdVolleyRpm();rpm.finishFirstVolley();rpm.update(true, true, atDistance(60));
        close("first override held until feed completes", 2800, shooter.getTargetFlywheelRpm());
        rpm.releaseVolleyRpm();rpm.update(true, true, atDistance(60));
        close("later volleys use map", 3400, shooter.getTargetFlywheelRpm());
        rpm.update(false, false, atDistance(60));
        close("disabling map restores most recent fixed setting", 2800, shooter.getTargetFlywheelRpm());
        check("fixed mode restores default feed requests", rpm.getVolleyFeedPowers() == null);
        rpm.update(false, true, atDistance(100));
        close("outside map holds endpoint as in TeleOp", 3400, shooter.getTargetFlywheelRpm());
        check("endpoint clamp shown", rpm.getMode(false, true, atDistance(100)).contains("endpoint"));
        shooter.stop();rpm.update(false, true, atDistance(40));
        check("map cannot restart parked/stopped shooter", !shooter.isEnabled());
    }

    private static void captureThroughDeparture() throws Exception {
        rows();
        AutonomousShooterRpm2026 rpm = new AutonomousShooterRpm2026();
        ShotSequenceController2026 shots = new ShotSequenceController2026();shots.reset();
        AutonomousShotCoordinator2026 coordinator = new AutonomousShotCoordinator2026(shots, rpm, new RobotLogging2026());
        rpm.reset(2800);rpm.start(2800, false, true, atDistance(40));
        Command command = coordinator.shoot(.8);command.start();
        for (int i=0;i<12 && !shots.isActive();i++) command.update();
        check("production autonomous command starts mapped volley", shots.isActive());
        check("gate wait remains in force", shots.isWaitingForGate());
        close("profile captured by real sequence controller", .5, shots.getActiveFeedPowers().feeder);
        ShotTable.SHOTS = new Shot[]{new Shot(40, 3100, .6, .7, .8), new Shot(60, 3500, .7, .8, .9)};
        rpm.start(2900, false, true, atDistance(60));
        rpm.update(false, true, atDistance(60));
        close("departing path cannot change RPM while feeding", 3000, shooter.getTargetFlywheelRpm());
        close("new table cannot change active intake feed", .3, shots.getActiveFeedPowers().intake);
        close("new table cannot change active feeder feed", .5, shots.getActiveFeedPowers().feeder);
        coordinator.cancel();rpm.update(false, true, atDistance(60));
        close("after feed release next pose gets current map", 3500, shooter.getTargetFlywheelRpm());
        close("next volley gets current feed powers", .9, rpm.getVolleyFeedPowers().feeder);
        rpm.start(2900, false, false, atDistance(60));
        Command fixed = coordinator.shoot(.8);fixed.start();
        for (int i=0;i<12 && !shots.isActive();i++) fixed.update();
        check("fixed autonomous keeps default feed profile", shots.getActiveFeedPowers() == null);
        coordinator.cancel();
    }

    private static void validationAndFallback() {
        rows();ShotTable.ENABLED = false;
        ShotTable.SHOTS = new Shot[]{new Shot(40, 3000, .3, .4, .5), new Shot(40, 3100, .4, .5, .6)};
        boolean failed=false;
        try { AutonomousShooterRpm2026.validateConfiguration(true); }
        catch (IllegalArgumentException expected) { failed=true; }
        check("invalid selected map fails at Init even if TeleOp disabled", failed);
        AutonomousShooterRpm2026.validateConfiguration(false);
        rows();ShotTable.SHOTS = new Shot[0];ShotTable.AIM_POINTS = new AimPoint[0];
        AutonomousShooterRpm2026 rpm = new AutonomousShooterRpm2026();
        rpm.reset(2800);rpm.start(2800, false, true, atDistance(40));
        close("empty map falls back to fixed if regression off", 2800, shooter.getTargetFlywheelRpm());
        check("empty map fallback is visible", rpm.getMode(false, true, atDistance(40)).contains("empty/unavailable"));
        check("empty map preserves normal feed defaults", rpm.getVolleyFeedPowers() == null);
        rpm.update(true, true, atDistance(40));
        close("empty map can use enabled regression fallback", Pickles2026Teleop.regressionFlywheelRpm(
                atDistance(40).getX(), atDistance(40).getY()), shooter.getTargetFlywheelRpm());
        close("invalid pose falls back to fixed", 2800, rpm.selectedRpm(true, true, new Pose(Double.NaN, 0, 0)));
        close("empty aim map preserves nominal aim", Pickles2026Teleop.SHOOT_TARGET_X,
                AutonomousShooterRpm2026.shotMapAimX(new Pose(20, 20, 0)));
    }

    private static void calibrationLogging() throws Exception {
        rows();
        RobotLogging2026 logger = new RobotLogging2026();
        logger.registerConfigurationClass(ShotTable.class);
        Method capture = RobotLogging2026.class.getDeclaredMethod("configuration");capture.setAccessible(true);
        String config = (String)capture.invoke(logger);
        check("configuration includes actual distance/RPM/feed rows",
                config.contains("ShotTable.SHOTS[0]=40.0,3000.0,0.3,0.4,0.5"));
        check("configuration includes actual aim rows", config.contains("ShotTable.AIM_POINTS[0]=20.0,61.0"));
        ShotTable.SHOTS = new Shot[]{new Shot(40, 3100, .4, .5, .6)};
        check("live row edits produce a changed configuration record",
                !config.equals((String)capture.invoke(logger)));
    }
    private static void close(String label, double expected, double actual) {
        check(label + ": " + actual + " vs " + expected, Math.abs(expected - actual) < 1e-8);
    }
    private static void check(String label, boolean condition) {
        checks++;
        if (!condition) throw new AssertionError(label);
    }
}

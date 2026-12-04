import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.util.AutonomousHandoff2026;
import org.firstinspires.ftc.teamcode.util.TurretController2026;
import org.firstinspires.ftc.teamcode.util.TurretController2026.Config;
import org.firstinspires.ftc.teamcode.util.TurretController2026.Mode;
import org.firstinspires.ftc.teamcode.util.TurretController2026.State;

/** Reproduces the Dec 4 shutdown sample and the following passive TeleOp restore. */
public final class AutonomousHandoff2026Test {
    private static int checks;
    public static void main(String[] args) {
        poseValidationAndLifecycle();
        decemberFourthTransition();
        validZeroEncoderValues();
        invalidAndDegradedTurret();
        System.out.println("Passed " + checks + " autonomous handoff checks.");
    }

    private static void poseValidationAndLifecycle() {
        AutonomousHandoff2026 cache = new AutonomousHandoff2026();
        check("no run cannot publish an invented position", !cache.publish() && !GlobalRobotData.hasAutonRun);
        check("null pose rejected", !cache.capture(null, 4, null));
        check("all-zero shutdown sentinel rejected", !cache.capture(new Pose(), 4, null));
        check("NaN X rejected", !cache.capture(new Pose(Double.NaN, 95, 0), 4, null));
        check("infinite Y rejected", !cache.capture(new Pose(13, Double.POSITIVE_INFINITY, 0), 4, null));
        check("NaN heading rejected", !cache.capture(new Pose(13, 95, Double.NaN), 4, null));
        check("zero heading is valid", cache.capture(new Pose(13, 95, 0), 3, null));
        check("zero X is valid", cache.capture(new Pose(0, 95, 0), 3, null));
        check("zero Y is valid", cache.capture(new Pose(13, 0, 0), 3, null));
        check("origin with nonzero heading is not the shutdown sentinel",
                cache.capture(new Pose(0, 0, .5), 3, null));
        Pose original = new Pose(13, 95, 0);
        cache.capture(original, 3, null);
        cache.capture(new Pose(), 4, null);
        check("valid cached reference publishes", cache.publish());
        close("last good X survives shutdown", 13, GlobalRobotData.endAutonPose.getX());
        close("last good Y survives shutdown", 95, GlobalRobotData.endAutonPose.getY());
        check("shutdown beam changes cannot overwrite ball count", GlobalRobotData.endAutonBallCount == 3);
        GlobalRobotData.endAutonPose = new Pose(999, 999, 0);
        cache.publish();
        close("published pose cannot mutate the cache", 95, GlobalRobotData.endAutonPose.getY());
        cache.reset();
        check("new run cannot reuse previous run", !cache.publish() && GlobalRobotData.endAutonPose == null
                && GlobalRobotData.endAutonTurret2026 == null && GlobalRobotData.endAutonBallCount == -1);
    }

    private static void decemberFourthTransition() {
        Config config = new Config();
        config.quadSign = 1;
        config.absoluteOffset = -117;
        config.minAngle = -90;
        config.maxAngle = 90;
        config.servoZeroOffset = -3.737;
        Sensors sensors = new Sensors(config);
        sensors.angle = 1.0337941628264105;
        sensors.origin = -22;
        TurretController2026 auto = calibrated(config, sensors);
        sensors.angle = 87.06895041282641;
        sensors.phaseOverride = 4.31336405529953;
        auto.update(30.059513854);
        TurretController2026.Snapshot good = auto.snapshot();
        check("logged final valid quadrature sample", good != null && good.encoderTicks == 1761);
        close("logged analog phase cached", 4.31336405529953, good.absoluteRaw);
        close("logged final turret angle cached", 87.06895041282641, good.measuredAngle);
        AutonomousHandoff2026 cache = new AutonomousHandoff2026();
        cache.capture(new Pose(13.057822880782481, 95.02121332123524,
                Math.toRadians(.20442756185848163)), 0, good);

        // The SDK-facing reads all returned zero in the very next recorded loop.
        sensors.shutdownZeros = true;
        auto.update(30.085033523);
        check("dummy encoder pair cannot replace coherent reference", auto.snapshot() == good);
        check("dummy pose cannot replace valid handoff", !cache.capture(new Pose(), 4, auto.snapshot()));
        check("rejected pose is recorded", cache.getRejectedSamples() == 1);
        sensors.forbidReads = true;
        check("snapshot at Stop does not read disengaged hardware", auto.snapshot() == good);
        cache.publish();
        auto.stop();
        close("TeleOp inherits real X", 13.057822880782481, GlobalRobotData.endAutonPose.getX());
        close("TeleOp inherits real Y", 95.02121332123524, GlobalRobotData.endAutonPose.getY());
        close("TeleOp inherits real heading", .20442756185848163,
                Math.toDegrees(GlobalRobotData.endAutonPose.getHeading()));

        sensors.forbidReads = sensors.shutdownZeros = false;
        sensors.angle = 86.87363791282641; // 1757 ticks, matching the first TeleOp sample.
        sensors.phaseOverride = 3.8709677419354875;
        TurretController2026 tele = new TurretController2026(Mode.TRACKING, config, sensors, 40);
        int writes = sensors.writes;
        check("valid cached reference eligible", tele.restore(GlobalRobotData.endAutonTurret2026));
        tele.update(40.08);
        tele.update(40.16);
        check("reference confirmed rather than rejected", tele.isRestoredFromAutonomous() && tele.isCalibrated());
        check("Init never moves turret", sensors.writes == writes);
        check("handoff disagreement is now small", tele.getHandoffCheckErrorDegrees() < .1);
        tele.start(40.2, false);
        check("Play does not recenter", tele.getState() == State.READY);
        close("turret motion between modes is accounted for", sensors.angle, tele.getMeasuredAngle());
    }

    private static void validZeroEncoderValues() {
        Config config = new Config();
        Sensors sensors = new Sensors(config);
        TurretController2026 auto = calibrated(config, sensors);
        TurretController2026.Snapshot zero = auto.snapshot();
        check("real zero count and zero phase remain valid", zero != null && zero.encoderTicks == 0
                && zero.absoluteRaw == 0 && zero.measuredAngle == 0);
        AutonomousHandoff2026 cache = new AutonomousHandoff2026();
        cache.capture(new Pose(13, 95, 0), 4, zero);
        cache.publish();
        check("legitimate encoder zero passes through handoff", GlobalRobotData.endAutonTurret2026 == zero);
    }

    private static void invalidAndDegradedTurret() {
        Config config = new Config();
        Sensors sensors = new Sensors(config);
        TurretController2026 auto = calibrated(config, sensors);
        AutonomousHandoff2026 cache = new AutonomousHandoff2026();
        TurretController2026.Snapshot good = auto.snapshot();
        cache.capture(new Pose(13, 95, 0), 4, good);
        sensors.phaseOverride = Double.POSITIVE_INFINITY;
        auto.update(2.2);
        check("invalid phase cannot poison saved pair", auto.snapshot() == good);
        auto.update(2.5);
        check("persistent encoder failure still disables reference export", auto.snapshot() == null);
        cache.capture(new Pose(13, 95, 0), 4, auto.snapshot());
        cache.publish();
        check("runtime fallback does not resurrect stale calibrated reference",
                GlobalRobotData.hasAutonRun && GlobalRobotData.endAutonTurret2026 == null);
    }

    private static TurretController2026 calibrated(Config config, Sensors sensors) {
        TurretController2026 turret = new TurretController2026(Mode.TRACKING, config, sensors, 0);
        turret.start(0, true);
        for (int i = 1; i <= 21; i++) turret.update(i * .1);
        check("fixture calibrated", turret.isCalibrated());
        return turret;
    }

    private static final class Sensors implements TurretController2026.Hardware {
        final Config config;
        double angle, phaseOverride = Double.NaN;
        int origin, writes;
        boolean shutdownZeros, forbidReads;
        Sensors(Config config) { this.config = config; }
        public int encoderTicks() {
            if (forbidReads) throw new AssertionError("Hardware was read during Stop");
            return shutdownZeros ? 0 : origin + (int)Math.round(angle * config.countsPerDegree() / config.quadSign);
        }
        public double absoluteVoltage() {
            if (forbidReads) throw new AssertionError("Hardware was read during Stop");
            if (shutdownZeros) return 0;
            double phase = Double.isNaN(phaseOverride)
                    ? (angle - config.absoluteOffset) * config.encoderRatio / config.absoluteSign : phaseOverride;
            phase = (phase % 360 + 360) % 360;
            return phase / 360 * config.absoluteMaxVoltage;
        }
        public void writeServos(double left, double right) { writes++; }
    }
    private static void close(String label, double expected, double actual) {
        check(label + ": expected " + expected + ", got " + actual, Math.abs(expected - actual) < 1e-8);
    }
    private static void check(String label, boolean condition) {
        checks++;
        if (!condition) throw new AssertionError(label);
    }
}

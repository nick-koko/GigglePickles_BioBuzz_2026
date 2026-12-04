import org.firstinspires.ftc.teamcode.util.TurretAimPrediction2026;
import org.firstinspires.ftc.teamcode.util.TurretAimPrediction2026.Settings;

/** Deterministic prediction limits and recovery; no robot hardware or scoring assumptions. */
public final class TurretPrediction2026Test {
    private static int checks;
    public static void main(String[] args) {
        Settings s = new Settings();
        TurretAimPrediction2026 p = new TurretAimPrediction2026();
        close("first observation has no lead", 0, sample(p, 0, 100, 0, 0, 1000, s));
        double previous = 0;
        for (int i = 1; i <= 100; i++) {
            double correction = sample(p, i * .01, 100, 0, 0, 1000, s);
            check("bounded correction", Math.abs(correction) <= 3);
            check("bounded correction rate", Math.abs(correction - previous) <= .300000001);
            previous = correction;
        }
        close("translation lead capped at two inches", Math.toDegrees(Math.atan2(-2, 100)), previous);
        for (int i = 101; i <= 300; i++) sample(p, i * .01, 100, 0, 0, 0, s);
        close("stop decays correction", 0, p.getCorrectionDegrees());
        p.reset();
        sample(p, 0, 100, 0, 0, 1000, s);
        double c = sample(p, .02, 100, 0, 0, 1000, s);
        check("moving sideways leads opposite robot motion", c < 0);
        close("stale observations reset lead", 0, sample(p, 1, 100, 0, 0, 1000, s));
        close("invalid velocity falls back to ordinary aim", 0,
                sample(p, 1.02, 100, 0, Double.NaN, 0, s));
        check("invalid pose has no guessed aim", p.calculate(2, Double.NaN, 0, 0, 0, 0, 0, 0, 0, s) == null);
        p.reset();
        for (int i = 0; i <= 100; i++) {
            double stationary = p.calculate(i * .01, 100, 0, 0, 0, .5, 0, 0, 20, s).correctionDegrees;
            close("rotation lead disabled", 0, stationary);
        }
        s.velocityTauSeconds = s.correctionTauSeconds = 0;
        s.correctionRateDegreesPerSecond = 10000;
        p.reset(); sample(p, 0, 1, 0, 0, 1000, s);
        close("near target angular correction capped", -3, sample(p, .02, 1, 0, 0, 1000, s));
        p.reset(); sample(p, 0, -100, 0, 0, 10, s);
        check("bearing wrap retains small correction", Math.abs(sample(p, .02, -100, 0, 0, 10, s)) < 1);
        p.reset(); sample(p, 0, 100, 0, 0, 1, s);
        close("velocity deadband removes stationary noise", 0, sample(p, .02, 100, 0, 0, 1, s));
        s.maxCorrectionDegrees = Double.NaN;
        boolean rejected = false;
        try { s.validate(); } catch (IllegalArgumentException expected) { rejected = true; }
        check("invalid settings rejected", rejected);
        System.out.println("Passed " + checks + " gentle turret prediction checks.");
    }
    private static double sample(TurretAimPrediction2026 p, double time, double x, double y,
                                 double vx, double vy, Settings s) {
        return p.calculate(time, x, y, 0, 0, 0, vx, vy, 0, s).correctionDegrees;
    }
    private static void check(String label, boolean passed) {
        checks++; if (!passed) throw new AssertionError(label);
    }
    private static void close(String label, double expected, double actual) {
        check(label + ": " + actual, Math.abs(expected - actual) < 1e-6);
    }
}

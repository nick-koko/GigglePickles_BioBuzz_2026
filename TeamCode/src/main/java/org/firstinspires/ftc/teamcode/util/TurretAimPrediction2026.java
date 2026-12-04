package org.firstinspires.ftc.teamcode.util;

/** Small, time-smoothed correction around the current goal bearing. No hardware or firing policy. */
public final class TurretAimPrediction2026 {
    public static final class Settings {
        public double translationSeconds = 0.06, rotationSeconds = 0.0;
        public double maxTranslationInches = 2.0, maxRotationDegrees = 2.0;
        public double maxCorrectionDegrees = 3.0, correctionRateDegreesPerSecond = 30.0;
        public double velocityTauSeconds = 0.06, rotationTauSeconds = 0.06, correctionTauSeconds = 0.04;
        public double translationDeadbandIps = 2.0, rotationDeadbandDegreesPerSecond = 3.0;

        public void validate() {
            for (double value : new double[]{translationSeconds, rotationSeconds, maxTranslationInches,
                    maxRotationDegrees, maxCorrectionDegrees, correctionRateDegreesPerSecond,
                    velocityTauSeconds, rotationTauSeconds, correctionTauSeconds,
                    translationDeadbandIps, rotationDeadbandDegreesPerSecond}) {
                if (!Double.isFinite(value) || value < 0)
                    throw new IllegalArgumentException("Turret prediction settings must be finite and nonnegative");
            }
            if (maxCorrectionDegrees >= 180)
                throw new IllegalArgumentException("Turret prediction correction limit must be less than 180 degrees");
        }
    }

    public static final class Aim {
        public final double normalBearingDegrees, headingDegrees, correctionDegrees;
        private Aim(double bearing, double heading, double correction) {
            normalBearingDegrees = bearing;
            headingDegrees = heading;
            correctionDegrees = correction;
        }
    }

    private double lastTime = Double.NaN;
    private double vx, vy, omega, correction;
    private double translationLeadX, translationLeadY, rotationLeadDegrees;

    public void reset() { lastTime = Double.NaN; vx = vy = omega = 0; clearCorrection(); }
    /** Keep velocity observations, but don't retain a correction rejected by turret travel limits. */
    public void clearCorrection() { correction = translationLeadX = translationLeadY = rotationLeadDegrees = 0; }

    public Aim calculate(double now, double targetX, double targetY, double robotX, double robotY,
                         double headingRadians, double velocityX, double velocityY, double angularVelocity,
                         Settings settings) {
        settings.validate();
        for (double value : new double[]{now, targetX, targetY, robotX, robotY, headingRadians}) {
            if (!Double.isFinite(value)) { reset(); return null; }
        }
        double dx = targetX - robotX, dy = targetY - robotY;
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || Math.hypot(dx, dy) < 1e-6) {
            reset(); return null;
        }
        double bearing = Math.toDegrees(Math.atan2(dy, dx));
        double heading = Math.toDegrees(headingRadians);
        if (!Double.isFinite(velocityX) || !Double.isFinite(velocityY) || !Double.isFinite(angularVelocity)) {
            reset(); return new Aim(bearing, heading, 0);
        }
        double dt = now - lastTime;
        if (!Double.isFinite(lastTime) || dt < 0 || dt > 0.25) {
            reset(); lastTime = now;
            return new Aim(bearing, heading, 0);
        }
        lastTime = now;
        if (dt == 0) return new Aim(bearing, heading, correction);

        double velocityAlpha = alpha(dt, settings.velocityTauSeconds);
        vx += velocityAlpha * (velocityX - vx);
        vy += velocityAlpha * (velocityY - vy);
        omega += alpha(dt, settings.rotationTauSeconds) * (angularVelocity - omega);
        if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)) {
            reset(); return new Aim(bearing, heading, 0);
        }

        // Subtract deadband continuously instead of jumping from zero to the full threshold value.
        double speed = Math.hypot(vx, vy);
        double scale = speed > settings.translationDeadbandIps
                ? 1.0 - settings.translationDeadbandIps / speed : 0;
        double leadX = vx * scale * settings.translationSeconds;
        double leadY = vy * scale * settings.translationSeconds;
        double leadDistance = Math.hypot(leadX, leadY);
        if (!Double.isFinite(leadDistance)) { reset(); return new Aim(bearing, heading, 0); }
        if (leadDistance > settings.maxTranslationInches) {
            double limitScale = settings.maxTranslationInches / leadDistance;
            leadX *= limitScale; leadY *= limitScale;
        }
        double rotation = Math.toDegrees(omega);
        rotation = Math.copySign(Math.max(0, Math.abs(rotation) - settings.rotationDeadbandDegreesPerSecond), rotation);
        double headingLead = clip(rotation * settings.rotationSeconds,
                -settings.maxRotationDegrees, settings.maxRotationDegrees);
        double predictedBearing = Math.toDegrees(Math.atan2(dy - leadY, dx - leadX));
        double desired = clip(wrapDegrees(predictedBearing - bearing - headingLead),
                -settings.maxCorrectionDegrees, settings.maxCorrectionDegrees);
        // Clamp before AND after smoothing so a live reduction of the limit applies immediately.
        correction = clip(correction, -settings.maxCorrectionDegrees, settings.maxCorrectionDegrees);
        double smoothed = correction + alpha(dt, settings.correctionTauSeconds) * (desired - correction);
        double maxStep = settings.correctionRateDegreesPerSecond * dt;
        correction += clip(smoothed - correction, -maxStep, maxStep);
        correction = clip(correction, -settings.maxCorrectionDegrees, settings.maxCorrectionDegrees);
        translationLeadX = leadX; translationLeadY = leadY; rotationLeadDegrees = headingLead;
        return new Aim(bearing, heading, correction);
    }

    // Cached geometric lookahead before angular correction smoothing; no extra sensor reads.
    public double getTranslationLeadX() { return translationLeadX; }
    public double getTranslationLeadY() { return translationLeadY; }
    public double getRotationLeadDegrees() { return rotationLeadDegrees; }
    public double getFilteredVelocityX() { return vx; }
    public double getFilteredVelocityY() { return vy; }
    public double getFilteredAngularVelocity() { return omega; }
    public double getCorrectionDegrees() { return correction; }

    private static double alpha(double dt, double tau) { return tau == 0 ? 1 : -Math.expm1(-dt / tau); }
    private static double wrapDegrees(double angle) { return ((angle + 180) % 360 + 360) % 360 - 180; }
    private static double clip(double value, double min, double max) { return Math.max(min, Math.min(max, value)); }
}

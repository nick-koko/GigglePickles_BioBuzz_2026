package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;

/** Chooses autonomous RPM/feed profiles without owning paths, timing, boost, or stop commands. */
public final class AutonomousShooterRpm2026 {

    /** Validate the opmode-owned values before Play, even when they serve as map/regression fallbacks. */
    public static void validateFixedTargets(double... targets) {
        for (double rpm : targets) {
            if (!Double.isFinite(rpm) || rpm <= 0) {
                throw new IllegalArgumentException("Autonomous fixed shot RPM must be finite and positive: " + rpm);
            }
        }
    }

    private double fixedRpm;
    private boolean started;
    private boolean previousUseRegression, previousUseShotMap;
    private boolean firstVolleyOverride;
    private boolean volleyHeld, applyAfterVolley;
    private double heldRpm;
    private IntakeWithSensorsSubsystem2026.ShotFeedPowers selectedFeedPowers, heldFeedPowers;

    public static void validateConfiguration(boolean useShotMap) {
        if (useShotMap) ShotTable.validateMapConfiguration();
    }

    /** Logical reset only: Init must not start the flywheel. */
    public void reset(double firstFixedRpm) {
        reset(firstFixedRpm, false);
    }

    public void reset(double firstFixedRpm, boolean firstVolleyOverride) {
        fixedRpm = firstFixedRpm;
        started = false;
        previousUseRegression = false;
        previousUseShotMap = false;
        this.firstVolleyOverride = firstVolleyOverride;
        volleyHeld = applyAfterVolley = false;
        selectedFeedPowers = heldFeedPowers = null;
    }

    /** Replaces an existing fixed-RPM start/change command, retaining its fallback value. */
    public void start(double fixedRpm, boolean useRegression, Pose pose) {
        start(fixedRpm, useRegression, pose, false);
    }

    /** Captures the opmode preload override for the entire first volley, including spin-up. */
    public void start(double fixedRpm, boolean useRegression, Pose pose, boolean firstVolleyOverride) {
        start(fixedRpm, useRegression, false, pose, firstVolleyOverride);
    }

    public void start(double fixedRpm, boolean useRegression, boolean useShotMap, Pose pose) {
        start(fixedRpm, useRegression, useShotMap, pose, false);
    }

    /** First-volley override wins; then map, regression (if enabled), and fixed fallback. */
    public void start(double fixedRpm, boolean useRegression, boolean useShotMap,
                      Pose pose, boolean firstVolleyOverride) {
        this.fixedRpm = fixedRpm;
        started = true;
        previousUseRegression = useRegression;
        previousUseShotMap = useShotMap;
        this.firstVolleyOverride = firstVolleyOverride;
        if (volleyHeld) {
            applyAfterVolley = true;
        } else {
            applySelection(useRegression, useShotMap, pose);
        }
    }

    public void holdVolleyRpm() {
        heldRpm = ShooterSubsystem2026.INSTANCE.getTargetFlywheelRpm();
        heldFeedPowers = selectedFeedPowers;
        volleyHeld = true;
    }

    /** Null retains the normal subsystem feed settings; mapped values never change mid-volley. */
    public IntakeWithSensorsSubsystem2026.ShotFeedPowers getVolleyFeedPowers() {
        return volleyHeld ? heldFeedPowers : selectedFeedPowers;
    }

    public void releaseVolleyRpm() { volleyHeld = false; }

    /** Called only after the first feed sequence finishes; subsequent updates may use map/regression. */
    public void finishFirstVolley() {
        firstVolleyOverride = false;
    }

    public void update(boolean useRegression, Pose pose) {
        update(useRegression, false, pose);
    }

    public void update(boolean useRegression, boolean useShotMap, Pose pose) {
        // A parking/Stop command must remain stopped. Never re-enable the shooter here.
        if (!started || volleyHeld || !ShooterSubsystem2026.INSTANCE.isEnabled()) return;
        // Fixed mode leaves the original one-shot commands alone. Switching back
        // from map/regression restores the fixed RPM most recently requested by the sequence.
        if (useShotMap || previousUseShotMap || useRegression || previousUseRegression || applyAfterVolley) {
            applySelection(useRegression, useShotMap, pose);
        }
        applyAfterVolley = false;
        previousUseRegression = useRegression;
        previousUseShotMap = useShotMap;
    }

    public double selectedRpm(boolean useRegression, Pose pose) {
        return selectedRpm(useRegression, false, pose);
    }

    public double selectedRpm(boolean useRegression, boolean useShotMap, Pose pose) {
        if (volleyHeld) return heldRpm;
        return selectedRpm(useRegression, pose, lookupMap(useShotMap, pose));
    }

    private double selectedRpm(boolean useRegression, Pose pose, ShotTable.Solution map) {
        if (firstVolleyOverride) return fixedRpm;
        if (map != null) return map.flywheelRpm;
        double regression = regressionRpm(pose);
        return useRegression && Double.isFinite(regression) && regression > 0
                ? regression : fixedRpm;
    }

    private void applySelection(boolean useRegression, boolean useShotMap, Pose pose) {
        ShotTable.Solution map = lookupMap(useShotMap, pose);
        selectedFeedPowers = map == null ? null : new IntakeWithSensorsSubsystem2026.ShotFeedPowers(
                map.intakePower, map.transferPower, map.feederPower);
        ShooterSubsystem2026.INSTANCE.spinUp(selectedRpm(useRegression, pose, map));
    }

    private static ShotTable.Solution lookupMap(boolean useShotMap, Pose pose) {
        return !useShotMap || pose == null ? null
                : ShotTable.lookupDistance(Pickles2026Teleop.regressionDistanceInches(pose.getX(), pose.getY()));
    }

    /** Same aim-X rows and nominal hive half as TeleOp, excluding manual tuning/trim overrides. */
    public static double shotMapAimX(Pose pose) {
        ShotTable.AimSolution aim = ShotTable.lookupAimX(pose.getX());
        return aim == null ? (pose.getX() > Pickles2026Teleop.SHOOT_TARGET_X_SPLIT
                ? Pickles2026Teleop.SHOOT_TARGET_X_AFTER : Pickles2026Teleop.SHOOT_TARGET_X) : aim.targetX;
    }

    public static double shotMapAimY(Pose pose) {
        return pose.getY() > Pickles2026Teleop.SHOOT_TARGET_Y_SPLIT
                ? Pickles2026Teleop.SHOOT_TARGET_Y_ABOVE_SPLIT : Pickles2026Teleop.SHOOT_TARGET_Y;
    }

    private static double regressionRpm(Pose pose) {
        return pose == null ? Double.NaN
                : Pickles2026Teleop.regressionFlywheelRpm(pose.getX(), pose.getY());
    }

    public String getMode(boolean useRegression, Pose pose) {
        return getMode(useRegression, false, pose);
    }

    public String getMode(boolean useRegression, boolean useShotMap, Pose pose) {
        if (volleyHeld) return heldFeedPowers == null ? "VOLLEY RPM HOLD" : "VOLLEY RPM HOLD (SHOT MAP)";
        if ((useRegression || useShotMap) && firstVolleyOverride) return "FIRST VOLLEY FIXED OVERRIDE";
        ShotTable.Solution map = lookupMap(useShotMap, pose);
        if (map != null) return map.clamped ? "SHOT MAP (endpoint hold)" : "SHOT MAP";
        double regression = regressionRpm(pose);
        boolean valid = Double.isFinite(regression) && regression > 0;
        String fallback = !useRegression ? "FIXED"
                : valid ? "TELEOP REGRESSION" : "FIXED FALLBACK (invalid pose/equation)";
        return useShotMap ? fallback + " (shot map empty/unavailable)" : fallback;
    }

    public void addTelemetry(Telemetry telemetry, boolean useRegression, Pose pose) {
        addTelemetry(telemetry, useRegression, false, pose);
    }

    public void addTelemetry(Telemetry telemetry, boolean useRegression, boolean useShotMap, Pose pose) {
        double regression = regressionRpm(pose);
        telemetry.addData("Auton RPM mode", getMode(useRegression, useShotMap, pose));
        telemetry.addData("Auton fixed / regression RPM", "%.0f / %.0f", fixedRpm, regression);
        telemetry.addData("Auton selected RPM", "%.0f", selectedRpm(useRegression, useShotMap, pose));
        telemetry.addData("Regression distance", "%.2f in", pose == null ? Double.NaN
                : Pickles2026Teleop.regressionDistanceInches(pose.getX(), pose.getY()));
        if (useShotMap) {
            ShotTable.Solution map = lookupMap(true, pose);
            telemetry.addData("Auton live map lookup", map == null ? "Empty/unavailable: using fallback"
                    : String.format("%.2f..%.2f in; %.0f RPM; feed %.2f / %.2f / %.2f",
                    map.lowerDistanceInches, map.upperDistanceInches, map.flywheelRpm,
                    map.intakePower, map.transferPower, map.feederPower));
        }
    }
}

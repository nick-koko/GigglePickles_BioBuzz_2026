package org.firstinspires.ftc.teamcode.subsystems.shot;

import com.bylazar.configurables.annotations.Configurable;

/** Shared calibration: robot X selects aim X; nominal goal distance selects RPM and feed powers. */
@Configurable
public final class ShotTable {
    private ShotTable() {}

    // Operator-selected captures from Downloads/shot_tuning2026, 2026-12-03.
    // Excluded volleys 27, 24 and 152 per team review.
    // Aim rows are sorted by robot X; shot rows by nominal distance (field inches).
    // TeleOp enable. Autonomous selects this same data independently with USE_SHOT_MAP.
    public static boolean ENABLED = true;
    public static AimPoint[] AIM_POINTS = {
            new AimPoint(17.315748319851135, 61.0), // 20261203_194657_143_66876fd4, volley 41
            new AimPoint(31.314010019377463, 61.0), // 20261203_194657_143_66876fd4, volley 158
            new AimPoint(35.0, 59.0), //Added based off auton
            new AimPoint(43.154979315329726, 61.0), // 20261203_194018_557_16dca8d4, volley 26
            new AimPoint(43.70598740465059, 61.0), // 20261203_194657_143_66876fd4, volley 17
            new AimPoint(49.22470453217274, 61.0), // 20261203_194018_557_16dca8d4, volley 12
            new AimPoint(53.801351231852856, 60.0), // 20261203_194657_143_66876fd4, volley 163
            new AimPoint(71.20336337352363, 58.5), // 20261203_194657_143_66876fd4, volley 98
            new AimPoint(92.19052772822343, 54.0), // samples (3).csv, volley 7, epoch_ms 1796354923607
            new AimPoint(98.74968280942421, 50.0), // samples (3).csv, volley 35, epoch_ms 1796355490093; team adjustment, captured target X was 38.0
            new AimPoint(103.12115526574803, 52.0), // samples (3).csv, volley 13, epoch_ms 1796355034323
            new AimPoint(105.53968534694883, 58.0), // 20261203_194657_143_66876fd4, volley 143
            new AimPoint(105.71629321481299, 58.0), // 20261203_194657_143_66876fd4, volley 118
            new AimPoint(106.48594172920768, 58.0), // 20261203_194657_143_66876fd4, volley 135
    };
    public static Shot[] SHOTS = {
            new Shot(43.82921, 2945.0, 0.4, 0.5, 0.3),
            new Shot(47.01658474148242, 2895.0, 0.4, 0.5, 0.3),
            new Shot(48.7468, 2933.3727, 0.4, 0.5, 0.3),// 20261203_194657_143_66876fd4, volley 163; previous intake/transfer/feeder: 0.4, 0.5, 0.3; close-range RPM -15 (was 2956.0
            new Shot(50.23695569672142, 2905.0, 0.4, 0.5, 0.3), // 20261203_194018_557_16dca8d4, volley 12; previous intake/transfer/feeder: 0.4, 0.4, 0.4; close-range RPM -15 (was 2900.0)
            new Shot(51.5796, 2941.789, 0.4, 0.5, 0.3),
            new Shot(52.00866692038937, 2910.0, 0.4, 0.5, 0.3), // 20261203_194018_557_16dca8d4, volley 26; previous intake/transfer/feeder: 0.4, 0.35, 0.4; close-range RPM -15 (was 2925.0)
            new Shot(52.5671627984864, 2933.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 158; previous intake/transfer/feeder: 0.4, 0.5, 0.3; close-range RPM -15 (was 2976.0)
            new Shot(52.662750875155886, 2935.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 98; previous intake/transfer/feeder: 0.4, 0.5, 0.3; close-range RPM -15 (was 2945.0)
            new Shot(53.31377504245257, 2950.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 17; previous intake/transfer/feeder: 0.33, 0.4, 0.4; close-range RPM -15 (was 2920.0)
            new Shot(54.78442532782565, 3060.0, 0.4, 0.5, 0.3), // samples (3).csv, volley 7, epoch_ms 1796354923607
            new Shot(61.08597520810877, 3125.0, 0.4, 0.5, 0.3), // samples (3).csv, volley 13, epoch_ms 1796355034323
            new Shot(62.464613715342686, 3125.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 143; previous intake/transfer/feeder: 0.4, 0.5, 0.3
            // Temporarily excluded: new Shot(64.40518410302032, 3270.0, 0.4, 0.5, 0.3), // samples (3).csv, volley 35, epoch_ms 1796355490093
            new Shot(66.08187408182586, 3150.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 118; reverted team adjustment of 3300.0; previous intake/transfer/feeder: 0.4, 0.5, 0.3
            new Shot(66.92281448381658, 3150.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 41; previous intake/transfer/feeder: 0.33, 0.4, 0.5
            new Shot(69.95245010887876, 3200.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 135; previous intake/transfer/feeder: 0.4, 0.5, 0.3
    };

    // Applied only by mapped TeleOp volleys starting with exactly one tracked ball.
    public static double SINGLE_BALL_FEEDER_POWER = 0.60;

    // Live stationary tuning overrides, not measured calibration rows. Panels edits are temporary;
    // copy successful results into AIM_POINTS/SHOTS in source to retain them after restart.
    public static boolean TUNING_MODE = false;
    // Change this number in Panels (1, 2, 3...) or press GP2 Y to keep the last completed tuning volley.
    // A normal Panels Save only applies settings; this explicit request keeps a calibration sample.
    public static int CAPTURE_REQUEST_ID = 0;
    public static double TUNING_TARGET_X = 58.5;
    public static double TUNING_FLYWHEEL_RPM = 3175.0;
    public static double TUNING_INTAKE_POWER = 0.40; // Previously 0.50
    public static double TUNING_TRANSFER_POWER = 0.50;
    public static double TUNING_FEEDER_POWER = 0.30; // Previously 0.66

    /** Field inches. Aim calibration is shared by both field halves. */
    public static final class AimPoint {
        public final double robotX, targetX;
        public AimPoint(double robotX, double targetX) {
            this.robotX = robotX;
            this.targetX = targetX;
        }
    }

    /** Feed values are setPower fractions [0,1] in the existing encoder-regulated feed mode. */
    public static final class Shot {
        public final double distanceInches, flywheelRpm, intakePower, transferPower, feederPower;
        public Shot(double distanceInches, double flywheelRpm,
                    double intakePower, double transferPower, double feederPower) {
            this.distanceInches = distanceInches;
            this.flywheelRpm = flywheelRpm;
            this.intakePower = intakePower;
            this.transferPower = transferPower;
            this.feederPower = feederPower;
        }
    }

    public static final class AimSolution {
        public final double targetX, lowerRobotX, upperRobotX;
        public final boolean clamped;
        private AimSolution(double targetX, double lower, double upper, boolean clamped) {
            this.targetX = targetX;
            lowerRobotX = lower;
            upperRobotX = upper;
            this.clamped = clamped;
        }
    }

    public static final class Solution {
        public final double flywheelRpm, intakePower, transferPower, feederPower;
        public final double lowerDistanceInches, upperDistanceInches;
        public final boolean clamped;
        private Solution(Shot low, Shot high, double fraction, boolean clamped) {
            flywheelRpm = interpolate(low.flywheelRpm, high.flywheelRpm, fraction);
            intakePower = interpolate(low.intakePower, high.intakePower, fraction);
            transferPower = interpolate(low.transferPower, high.transferPower, fraction);
            feederPower = interpolate(low.feederPower, high.feederPower, fraction);
            lowerDistanceInches = low.distanceInches;
            upperDistanceInches = high.distanceInches;
            this.clamped = clamped;
        }
    }

    /** Linear interpolation within measured rows; hold the nearest endpoint outside them. */
    public static Solution lookupDistance(double distanceInches) {
        Shot[] rows = shotSnapshot();
        if (rows.length == 0 || !Double.isFinite(distanceInches) || distanceInches < 0) return null;
        if (distanceInches <= rows[0].distanceInches)
            return new Solution(rows[0], rows[0], 0, distanceInches < rows[0].distanceInches);
        for (int i = 1; i < rows.length; i++) {
            if (distanceInches == rows[i].distanceInches)
                return new Solution(rows[i], rows[i], 0, false);
            if (distanceInches < rows[i].distanceInches) {
                double fraction = (distanceInches - rows[i - 1].distanceInches)
                        / (rows[i].distanceInches - rows[i - 1].distanceInches);
                return new Solution(rows[i - 1], rows[i], fraction, false);
            }
        }
        Shot last = rows[rows.length - 1];
        return new Solution(last, last, 0, true);
    }

    /** Target X never feeds back into the distance used for RPM/feed calibration. */
    public static AimSolution lookupAimX(double robotX) {
        AimPoint[] rows = aimSnapshot();
        if (rows.length == 0 || !Double.isFinite(robotX)) return null;
        if (robotX <= rows[0].robotX)
            return new AimSolution(rows[0].targetX, rows[0].robotX, rows[0].robotX, robotX < rows[0].robotX);
        for (int i = 1; i < rows.length; i++) {
            if (robotX == rows[i].robotX)
                return new AimSolution(rows[i].targetX, rows[i].robotX, rows[i].robotX, false);
            if (robotX < rows[i].robotX) {
                double fraction = (robotX - rows[i - 1].robotX) / (rows[i].robotX - rows[i - 1].robotX);
                return new AimSolution(interpolate(rows[i - 1].targetX, rows[i].targetX, fraction),
                        rows[i - 1].robotX, rows[i].robotX, false);
            }
        }
        AimPoint last = rows[rows.length - 1];
        return new AimSolution(last.targetX, last.robotX, last.robotX, true);
    }

    /** Validate selected settings at Init; lookups also validate edits made during a run. */
    public static void validateConfiguration() {
        if (ENABLED) {
            validateMapConfiguration();
            requireFinite(SINGLE_BALL_FEEDER_POWER, "SINGLE_BALL_FEEDER_POWER");
            if (SINGLE_BALL_FEEDER_POWER < 0 || SINGLE_BALL_FEEDER_POWER > 1)
                throw new IllegalArgumentException("SINGLE_BALL_FEEDER_POWER must be between zero and one");
        }
        if (TUNING_MODE) {
            requireFinite(TUNING_TARGET_X, "TUNING_TARGET_X");
            validateShot(new Shot(0, TUNING_FLYWHEEL_RPM, TUNING_INTAKE_POWER,
                    TUNING_TRANSFER_POWER, TUNING_FEEDER_POWER), "Tuning override");
        }
    }

    /** Autonomous shares calibration rows, without inheriting TeleOp's enable/tuning switches. */
    public static void validateMapConfiguration() {
        shotSnapshot();
        aimSnapshot();
    }

    private static Shot[] shotSnapshot() {
        Shot[] selected = SHOTS;
        if (selected == null) throw new IllegalArgumentException("ShotTable.SHOTS must be an array (empty is allowed)");
        Shot[] rows = selected.clone();
        double previous = -1;
        for (int i = 0; i < rows.length; i++) {
            validateShot(rows[i], "ShotTable.SHOTS[" + i + "]");
            if (rows[i].distanceInches <= previous)
                throw new IllegalArgumentException("ShotTable.SHOTS distances must be strictly increasing; row " + i);
            previous = rows[i].distanceInches;
        }
        return rows;
    }

    private static AimPoint[] aimSnapshot() {
        AimPoint[] selected = AIM_POINTS;
        if (selected == null) throw new IllegalArgumentException("ShotTable.AIM_POINTS must be an array (empty is allowed)");
        AimPoint[] rows = selected.clone();
        double previous = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < rows.length; i++) {
            if (rows[i] == null) throw new IllegalArgumentException("Null ShotTable.AIM_POINTS row " + i);
            requireFinite(rows[i].robotX, "Aim robot X");
            requireFinite(rows[i].targetX, "Aim target X");
            if (rows[i].robotX <= previous)
                throw new IllegalArgumentException("ShotTable.AIM_POINTS robot X values must be strictly increasing; row " + i);
            previous = rows[i].robotX;
        }
        return rows;
    }

    private static void validateShot(Shot row, String label) {
        if (row == null) throw new IllegalArgumentException(label + " must not be null");
        if (!Double.isFinite(row.distanceInches) || row.distanceInches < 0
                || !Double.isFinite(row.flywheelRpm) || row.flywheelRpm <= 0)
            throw new IllegalArgumentException(label + ": distance must be finite >= 0; flywheel RPM must be finite > 0");
        double[] powers = {row.intakePower, row.transferPower, row.feederPower};
        for (double power : powers) if (!Double.isFinite(power) || power < 0 || power > 1)
            throw new IllegalArgumentException(label + ": shooting feed powers must be finite in [0,1]");
    }

    private static void requireFinite(double value, String label) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException(label + " must be finite");
    }

    private static double interpolate(double low, double high, double fraction) {
        return low * (1.0 - fraction) + high * fraction;
    }
}

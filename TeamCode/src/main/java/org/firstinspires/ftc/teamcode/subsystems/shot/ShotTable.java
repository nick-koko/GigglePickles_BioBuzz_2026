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
            new AimPoint(7.5048023133766, 59.5), // practice 20261204_182355_304 TeleOp seq 8; user correction, previous 61.000000
            new AimPoint(8.329550675519808, 59.870135138090504), // practice 20261204_204636_694 observation 9, log seq 11; latest accepted setting
            new AimPoint(9.872915312999817, 60.59519013326984), // practice 20261204_212526_024 observation 10, log seq 10; latest accepted setting
            new AimPoint(10.62563918706939, 61.0), // practice 20261204_182355_304 TeleOp seq 4; preserve user-reported perfect setting
            new AimPoint(11.154999019592767, 62.0), // practice 20261204_212526_024 observation 1, log seq 1; user delta +1 from 61.000000
            new AimPoint(17.20337514802227, 60.75), // practice 20261204_212526_024 observation 17, log seq 18; user delta -0.25 from 61.000000
            new AimPoint(17.388174702802043, 60.425337203205444), // practice 20261204_212526_024 observation 6, log seq 6; user delta -0.5 from 60.925337
            new AimPoint(18.46096849816991, 59.8194172071689), // practice 20261204_212526_024 observation 7, log seq 7; latest accepted setting
            new AimPoint(20.58280163862574, 62.1992428230407), // practice 20261204_202301_677 TeleOp seq 10; user delta +1.5 from 60.6992428230407
            new AimPoint(22.105861874077263, 59.0), // practice 20261204_195002_362 TeleOp seq 16; user delta -2 from 61.0
            new AimPoint(23.184598186823326, 59.0), // practice 20261204_204636_694 observation 21, log seq 24; latest accepted setting
            new AimPoint(24.110777847410187, 59.0), // practice 20261204_204636_694 observation 17, log seq 19; latest accepted setting
            new AimPoint(24.935764102485237, 59.0), // practice 20261204_195002_362 TeleOp seq 15; user delta -2 from 61.0
            new AimPoint(26.126603254183074, 61.0), // practice 20261204_192202_832 TeleOp seq 17; preserve unadjusted lookup
            new AimPoint(28.517576202632874, 61.0), // practice 20261204_192202_832 TeleOp seq 18; preserve unadjusted lookup
            new AimPoint(29.281361497293307, 60.04072287120386), // practice 20261204_204636_694 observation 23, log seq 26; latest accepted setting
            new AimPoint(30.075777309147394, 59.85971143842136), // practice 20261204_204636_694 observation 20, log seq 23; latest accepted setting
            new AimPoint(31.65464626522515, 60.81517245155932), // practice 20261204_204636_694 observation 13, log seq 15; latest accepted setting
            new AimPoint(32.61036549966167, 60.296603904460284), // practice 20261204_204636_694 observation 3, log seq 3; latest accepted setting
            new AimPoint(32.640265517347444, 60.280380302202566), // practice 20261204_202301_677 TeleOp seq 2; latest accepted perfect setting
            new AimPoint(34.840090293583906, 60.08676621871288), // practice 20261204_212526_024 observation 16, log seq 17; user delta +1 from 59.086766
            new AimPoint(36.02119265578863, 53.0), // practice 20261204_182355_304 TeleOp seq 16; user correction, previous 59.250446
            new AimPoint(37.7772918460876, 59.6811278701509), // practice 20261204_182355_304 TeleOp seq 7; preserve user-reported perfect setting
            new AimPoint(37.78296763502707, 59.68251985134914), // practice 20261204_204636_694 observation 8, log seq 10; latest accepted setting
            new AimPoint(37.88873627429872, 59.708459497590255), // practice 20261204_195002_362 TeleOp seq 1; latest accepted setting
            new AimPoint(39.59482988973302, 60.126877141452866), // practice 20261204_212526_024 observation 8, log seq 8; latest accepted setting
            new AimPoint(40.59813972533219, 60.37293781108894), // practice 20261204_212526_024 observation 15, log seq 15; latest accepted setting
            new AimPoint(41.67314183993602, 61.63658093586868), // practice 20261204_212526_024 observation 9, log seq 9; user delta +1 from 60.636581
            new AimPoint(43.154979315329726, 61.0), // 20261203_194018_557_16dca8d4, volley 26
            new AimPoint(43.70598740465059, 61.0), // 20261203_194657_143_66876fd4, volley 17
            new AimPoint(46.156106783649115, 59.0), // practice 20261204_182355_304 TeleOp seq 20; user correction, previous 61.000000
            new AimPoint(46.87322181040847, 58.203862038156146), // practice 20261204_204636_694 observation 6, log seq 6; latest accepted setting
            new AimPoint(47.03410952109991, 58.98354487038), // practice 20261204_204636_694 observation 5, log seq 5; latest accepted setting
            new AimPoint(48.565356637549215, 60.570261110345434), // practice 20261204_192202_832 TeleOp seq 2; preserve unadjusted lookup
            new AimPoint(49.12518839197835, 60.93513901244158), // practice 20261204_195002_362 TeleOp seq 9; latest accepted setting
            new AimPoint(49.19701763964075, 60.92106386254944), // practice 20261204_202301_677 TeleOp seq 3; latest accepted perfect setting
            new AimPoint(49.22744871124508, 60.915100805603295), // practice 20261204_202301_677 TeleOp seq 4; latest accepted perfect setting
            new AimPoint(52.96617402805118, 60.18248671103672), // practice 20261204_195002_362 TeleOp seq 18; latest accepted setting
            new AimPoint(53.236367533526085, 58.123449270918435), // practice 20261204_195002_362 TeleOp seq 14; user delta -2 from 60.123449270918435
            new AimPoint(53.801351231852856, 60.0), // 20261203_194657_143_66876fd4, volley 163
            new AimPoint(54.85344834215059, 60.58456261358381), // practice 20261204_195002_362 TeleOp seq 11; latest accepted setting
            new AimPoint(54.88403800904281, 60.601558740131594), // practice 20261204_204636_694 observation 12, log seq 14; latest accepted setting
            new AimPoint(55.434080108882874, 60.90717125851656), // practice 20261204_204636_694 observation 18, log seq 20; latest accepted setting
            new AimPoint(56.13847867710384, 61.298546792213656), // practice 20261204_192202_832 TeleOp seq 11; user delta +1.5; previous 59.798547
            new AimPoint(56.913706862081696, 59.73172450361852), // practice 20261204_192202_832 TeleOp seq 5; preserve unadjusted lookup
            new AimPoint(58.30467884934794, 59.61182699039342), // practice 20261204_204636_694 observation 7, log seq 9; latest accepted setting
            new AimPoint(58.810338298166826, 59.56824069893164), // practice 20261204_204636_694 observation 4, log seq 4; latest accepted setting
            new AimPoint(61.87255859375001, 59.304286714416506), // practice 20261204_204636_694 observation 15, log seq 17; latest accepted setting
            new AimPoint(66.15697665477363, 58.9349830362432), // practice 20261204_202301_677 TeleOp seq 7; latest accepted perfect setting
            new AimPoint(66.35186623400591, 58.91818415307564), // practice 20261204_204636_694 observation 14, log seq 16; latest accepted setting
            new AimPoint(67.28523795060285, 57.83773037775946), // practice 20261204_204636_694 observation 10, log seq 12; user delta -1 from 58.837730
            new AimPoint(68.87079193836122, 58.701060493709534), // practice 20261204_204636_694 observation 11, log seq 13; latest accepted setting
            new AimPoint(70.03393939160925, 58.60080075560177), // practice 20261204_212526_024 observation 13, log seq 13; latest accepted setting
            new AimPoint(71.36515459676428, 57.85669025735837), // practice 20261204_212526_024 observation 14, log seq 14; latest accepted setting
            new AimPoint(73.3000074972318, 57.56385830380685), // practice 20261204_192202_832 TeleOp seq 15; preserve unadjusted lookup
            new AimPoint(76.888297974594, 52.584612969254145), // practice 20261204_195002_362 TeleOp seq 13; user delta -2 from 54.584612969254145
            new AimPoint(78.4125717042938, 54.527646016599064), // practice 20261204_202301_677 TeleOp seq 8; latest accepted perfect setting
            new AimPoint(79.02272622416338, 55.00869142770821), // practice 20261204_192202_832 TeleOp seq 6; retain previous value pending conflicting-pair retest
            new AimPoint(79.10552738219735, 54.97172110181828), // practice 20261204_204636_694 observation 22, log seq 25; latest accepted setting
            new AimPoint(79.21091635396162, 54.92466542380795), // practice 20261204_192202_832 TeleOp seq 22; retain previous value pending conflicting-pair retest
            new AimPoint(79.95331531434547, 54.59318779526478), // practice 20261204_192202_832 TeleOp seq 41; preserve unadjusted lookup
            new AimPoint(80.79068882258859, 54.46930447978466), // practice 20261204_212526_024 observation 11, log seq 11; user delta +0.25 from 54.219304
            new AimPoint(82.29002945066438, 53.549855972588446), // practice 20261204_212526_024 observation 4, log seq 4; latest accepted setting
            new AimPoint(83.17857637180119, 53.1531239700066), // practice 20261204_212526_024 observation 3, log seq 3; latest accepted setting
            new AimPoint(83.23491134042816, 53.127970672654364), // practice 20261204_192202_832 TeleOp seq 21; preserve unadjusted lookup
            new AimPoint(84.04160386934056, 52.862009831959526), // practice 20261204_212526_024 observation 12, log seq 12; latest accepted setting
            new AimPoint(87.51564806840551, 51.71664194682488), // practice 20261204_204636_694 observation 19, log seq 21; user delta +0.5 from 51.216642
            new AimPoint(89.17810154712107, 51.84296388742954), // practice 20261204_195002_362 TeleOp seq 8; latest accepted setting
            new AimPoint(89.21992264394686, 51.87290972201511), // practice 20261204_195002_362 TeleOp seq 6; latest accepted setting
            new AimPoint(90.96152958907481, 53.25942748441914), // practice 20261204_204636_694 observation 1, log seq 1; latest accepted setting
            new AimPoint(91.8908018577756, 55.28538245003866), // practice 20261204_202301_677 TeleOp seq 5; user delta +1.5 from 53.78538245003866
            new AimPoint(94.88945427842029, 52.35410108967708), // practice 20261204_202301_677 TeleOp seq 1; latest accepted perfect setting
            new AimPoint(95.29688076710138, 53.60563830223738), // practice 20261204_202301_677 TeleOp seq 11; user delta +1.5 from 52.10563830223738
            new AimPoint(96.04814183993602, 52.64189564737977), // practice 20261204_212526_024 observation 5, log seq 5; latest accepted setting
            new AimPoint(97.52571166031004, 50.74642000926138), // practice 20261204_195002_362 TeleOp seq 7; latest accepted setting
            new AimPoint(98.05900513656496, 51.92119917233779), // practice 20261204_202301_677 TeleOp seq 6; user delta +1.5 from 50.42119917233779
            new AimPoint(98.74968280942421, 50.0), // samples (3).csv, volley 35, epoch_ms 1796355490093; team adjustment, captured target X was 38.0
            new AimPoint(103.2302688238189, 52.270693903505304), // practice 20261204_204636_694 observation 16, log seq 18; latest accepted setting
            new AimPoint(104.74586306594489, 56.03064939194023), // practice 20261204_212526_024 observation 2, log seq 2; latest accepted setting
            new AimPoint(105.53968534694883, 58.0), // 20261203_194657_143_66876fd4, volley 143
            new AimPoint(105.71629321481299, 58.0), // 20261203_194657_143_66876fd4, volley 118
            new AimPoint(106.07448788139764, 58.0), // practice 20261204_195002_362 TeleOp seq 5; latest accepted setting
            new AimPoint(106.48594172920768, 58.0), // 20261203_194657_143_66876fd4, volley 135
            new AimPoint(108.693328617126, 57.0), // practice 20261204_204636_694 observation 2, log seq 2; user delta -1 from 58.000000
    };
    public static Shot[] SHOTS = {
            new Shot(43.14239363461426, 2965.48338381613, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 14, log seq 16; latest accepted setting
            new Shot(44.498398127991194, 2988.7313320845587, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 13, log seq 13; user delta +33 from 2955.731332
            new Shot(46.4424671792368, 2906.005196840249, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 9, log seq 9; latest accepted setting
            new Shot(47.46126542017686, 2966.31655537495, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 11, log seq 13; user delta +40 from 2926.316555
            new Shot(48.21703593640836, 2970.4648811988745, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 12, log seq 14; user delta +40 from 2930.464881
            new Shot(48.74681396368381, 2933.372763716511, 0.4, 0.5, 0.3), // Solo turret last shot (42.924,14.3419): +33 RPM from previous interpolation 2900.372763716511
            new Shot(48.772211794172804, 2932.8891810965497, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 18, log seq 20; latest accepted setting
            new Shot(49.15507740706414, 2925.59930032286, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 23, log seq 26; latest accepted setting
            new Shot(49.75343855115408, 2914.206317372307, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 8, log seq 8; latest accepted setting
            new Shot(50.18367848684248, 2914.3242175914656, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 15, log seq 15; latest accepted setting
            new Shot(51.53180028304996, 2937.343871791226, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 13, log seq 15; latest accepted setting
            new Shot(52.224351785328466, 2951.912222916943, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 14, log seq 14; user delta +25 from 2926.912223
            new Shot(52.532376563065775, 2960.861484483087, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 3, log seq 3; user delta +33 from 2927.861484
            new Shot(53.04346618247371, 2987.4214565103857, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 4, log seq 4; user delta +33 from 2954.421457
            new Shot(54.35764501296476, 3081.576929052703, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 12, log seq 12; user delta +33 from 3048.576929
            new Shot(55.730404067988836, 3069.7576975948405, 0.4, 0.5, 0.3), // practice 20261204_195002_362 TeleOp seq 16; latest accepted setting
            new Shot(55.78265240550488, 3070.296635158307, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 11, log seq 11; latest accepted setting
            new Shot(56.44073424507647, 3077.08469847365, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 22, log seq 25; latest accepted setting
            new Shot(56.97085558081179, 3032.552859081346, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 16, log seq 17; user delta -50 from 3082.552859
            new Shot(58.16146326292729, 3094.8338853062833, 0.4, 0.5, 0.3), // practice 20261204_192202_832 TeleOp seq 10; preserve unadjusted lookup
            new Shot(58.61751642846467, 3099.538038462744, 0.4, 0.5, 0.3), // practice 20261204_192202_832 TeleOp seq 9; preserve unadjusted lookup
            new Shot(58.846408477995325, 3126.899042263737, 0.4, 0.5, 0.3), // practice 20261204_192202_832 TeleOp seq 29; user delta +25; previous 3101.899042
            new Shot(58.878803892333, 3142.2331984589514, 0.4, 0.5, 0.3), // practice 20261204_192202_832 TeleOp seq 26; user delta +40; previous 3102.233198
            new Shot(59.44180597254711, 3108.0405214047587, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 5, log seq 5; latest accepted setting
            new Shot(61.05918418281714, 3138.4950334974656, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 7, log seq 7; latest accepted setting
            new Shot(61.39654536032113, 3125.0, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 17, log seq 18; latest accepted setting
            new Shot(62.464613715342686, 3125.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 143; previous intake/transfer/feeder: 0.4, 0.5, 0.3
            new Shot(63.133497767102895, 3079.622863603889, 0.4, 0.5, 0.3), // practice 20261204_182355_304 TeleOp seq 21; user correction, previous 3129.622864
            new Shot(63.814515875391514, 3114.329589408028, 0.4, 0.5, 0.3), // practice 20261204_182355_304 TeleOp seq 15; user correction, previous 3134.329589
            // Temporarily excluded: new Shot(64.40518410302032, 3270.0, 0.4, 0.5, 0.3), // samples (3).csv, volley 35, epoch_ms 1796355490093
            new Shot(65.13469786926927, 3101.347146462218, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 2, log seq 2; latest accepted setting
            new Shot(65.96165158777193, 3106.893480996421, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 6, log seq 6; latest accepted setting
            new Shot(65.96474877521202, 3106.91425366758, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 21, log seq 24; user delta -40 from 3146.914254
            new Shot(67.04809856900903, 3151.026327202772, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 16, log seq 18; latest accepted setting
            new Shot(67.70735938733112, 3156.4269917047814, 0.4, 0.5, 0.3), // practice 20261204_195002_362 TeleOp seq 5; latest accepted setting
            new Shot(68.72751355782286, 3164.7840944811514, 0.4, 0.5, 0.3), // practice 20261204_182355_304 TeleOp seq 13; user correction, previous 3179.784094
            new Shot(69.95245010887876, 3200.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 135; previous intake/transfer/feeder: 0.4, 0.5, 0.3
            new Shot(70.88785709614687, 3200.0, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 1, log seq 1; latest accepted setting
            new Shot(70.91477650951455, 3200.0, 0.4, 0.5, 0.3), // practice 20261204_182355_304 TeleOp seq 9; preserve user-reported perfect setting
            new Shot(71.59839676550351, 3182.122395383681, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 2, log seq 2; latest accepted setting
            new Shot(73.51396756193203, 3232.3609737179263, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 10, log seq 10; user delta +33 from 3199.360974
            new Shot(74.31228330681607, 3185.0, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 9, log seq 11; user delta -15 from 3200.000000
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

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
            // Disabled pending retest: new AimPoint(36.02119265578863, 53.0), // practice 20261204_182355_304 TeleOp seq 16; user correction, previous 59.250446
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
            // Disabled pending retest: new AimPoint(53.236367533526085, 58.123449270918435), // practice 20261204_195002_362 TeleOp seq 14; user delta -2 from 60.123449270918435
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
            new Shot(40.346625853089925, 2965.48338381613, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 12, log seq 12; accepted base RPM
            new Shot(40.94115031940584, 2965.48338381613, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 9, log seq 10; latest accepted base RPM
            new Shot(42.935121114088446, 2965.48338381613, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 2; preserve logged base pending conflicting-distance retest
            new Shot(43.14239363461426, 2965.48338381613, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 14, log seq 16; latest accepted setting
            new Shot(43.42452617949866, 2963.3137935151462, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 11; preserve logged base pending conflicting-distance retest
            new Shot(43.94772765106413, 2959.290390831724, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 11, log seq 13; user delta -20 from 2979.290391; optional suggestion confirmed
            new Shot(44.458668350529386, 3013.050186988315, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 22, log seq 26; user delta +25 from 2988.050187; optional suggestion confirmed
            new Shot(46.472394097227394, 2915.4252312426083, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 15, log seq 15; accepted base RPM
            new Shot(47.006963659866834, 2939.422558852418, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 14, log seq 14; accepted base RPM
            new Shot(47.27589916491616, 2955.343145496516, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 4, log seq 4; accepted base RPM
            new Shot(48.06318346925772, 2951.3419836710314, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 7; preserve logged base pending conflicting-distance retest
            new Shot(48.28068483771749, 2946.4990728957173, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 5; preserve logged base pending conflicting-distance retest
            new Shot(48.68927428453946, 2937.401372735455, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 12, log seq 14; latest accepted base RPM
            // Disabled pending retest: new Shot(49.40315729781082, 2880.8757817696105, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 14, log seq 14; user delta -40 from 2920.875782
            new Shot(50.379386568780994, 2917.666001978452, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 8, log seq 8; accepted base RPM
            new Shot(50.51488952782506, 2919.9797627002313, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 1, log seq 1; accepted base RPM
            new Shot(51.18343750499955, 2971.462194109876, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 10, log seq 10; user delta +33 from 2938.462194
            new Shot(51.529688804791704, 2962.3078175567402, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 3, log seq 3; user delta +25 from 2937.307818
            new Shot(51.56777028190499, 2961.737930272624, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 6, log seq 6; accepted base RPM
            new Shot(52.224351785328466, 2951.912222916943, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 14, log seq 14; user delta +25 from 2926.912223
            new Shot(52.736741126624636, 2971.4817688429666, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 3, log seq 3; accepted base RPM
            new Shot(53.704465329685256, 3009.5680431719547, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 6, log seq 6; accepted base RPM
            new Shot(54.52366763615539, 3022.317637594081, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 9, log seq 9; user delta -50 from 3072.317638
            new Shot(55.05736939261411, 3042.552416324473, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 1, log seq 1; user delta -33 from 3075.552416
            new Shot(55.97898837488546, 3057.321825508647, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 4, log seq 4; user delta -15 from 3072.321826
            new Shot(56.68452237280737, 3071.02500261437, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 13, log seq 13; user delta +30 from 3041.025003
            new Shot(58.16146326292729, 3094.8338853062833, 0.4, 0.5, 0.3), // practice 20261204_192202_832 TeleOp seq 10; preserve unadjusted lookup
            new Shot(58.7432372477724, 3114.5662922705806, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 10, log seq 10; accepted base RPM
            new Shot(58.82646401936381, 3124.5149471868467, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 5, log seq 5; accepted base RPM
            new Shot(59.122560444798026, 3127.429187299508, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 13, log seq 15; latest accepted base RPM
            new Shot(59.52625634477222, 3116.4821810666785, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 9; preserve logged base pending conflicting-distance retest
            new Shot(59.52652616573738, 3116.474864341917, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 2; preserve logged base pending conflicting-distance retest
            new Shot(59.97556710705438, 3104.2982383625417, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 16; preserve logged base pending conflicting-distance retest
            new Shot(60.328308368751486, 3094.7329671011257, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 23, log seq 27; user delta -30 from 3124.732967
            new Shot(61.413136445432116, 3115.0, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 19, log seq 23; user delta -10 from 3125.000000
            new Shot(62.68888795182706, 3161.8296326710483, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 7, log seq 7; user delta +50 from 3111.829633
            // Disabled pending retest: new Shot(63.18908601454023, 3082.455807454073, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 25, log seq 29; latest accepted base RPM
            new Shot(63.71856736787512, 3109.439765626313, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 26, log seq 30; latest accepted base RPM
            new Shot(64.58204863236064, 3106.2857235651854, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 17, log seq 17; accepted base RPM
            new Shot(65.41655220293671, 3103.237528462392, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 8, log seq 9; latest accepted base RPM
            new Shot(65.96165158777193, 3106.893480996421, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 6, log seq 6; latest accepted setting
            new Shot(65.96474877521202, 3106.91425366758, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 21, log seq 24; user delta -40 from 3146.914254
            new Shot(66.60118021896085, 3132.8286082070863, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 11, log seq 11; accepted base RPM
            new Shot(68.18033063220805, 3190.301572055513, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 10, log seq 11; user delta +30 from 3160.301572
            new Shot(68.72751355782286, 3164.7840944811514, 0.4, 0.5, 0.3), // practice 20261204_182355_304 TeleOp seq 13; user correction, previous 3179.784094
            new Shot(69.07959808658627, 3174.9062314105236, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 8; preserve logged base pending conflicting-distance retest
            new Shot(69.47347185609702, 3186.229774202586, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 12; preserve logged base pending conflicting-distance retest
            new Shot(69.95245010887876, 3200.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 135; previous intake/transfer/feeder: 0.4, 0.5, 0.3
            new Shot(71.07771220328458, 3225.7390087763097, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 1, log seq 1; user delta +30 from 3195.739009
            // Disabled pending retest: new Shot(71.59839676550351, 3182.122395383681, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 2, log seq 2; latest accepted setting
            new Shot(73.51396756193203, 3232.3609737179263, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 10, log seq 10; user delta +33 from 3199.360974
            new Shot(74.31228330681607, 3185.0, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 9, log seq 11; user delta -15 from 3200.000000
            // Temporarily excluded: new Shot(64.40518410302032, 3270.0, 0.4, 0.5, 0.3), // samples (3).csv, volley 35, epoch_ms 1796355490093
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
        public final boolean positionBased;
        public final double nearestPositionDistanceInches;
        public final int positionPointsUsed;
        private AimSolution(double targetX, double lower, double upper, boolean clamped) {
            this(targetX, lower, upper, clamped, false, Double.NaN, 0);
        }
        private AimSolution(double targetX, double lower, double upper, boolean clamped,
                            boolean positionBased, double nearest, int count) {
            this.targetX = targetX;
            lowerRobotX = lower;
            upperRobotX = upper;
            this.clamped = clamped;
            this.positionBased = positionBased;
            nearestPositionDistanceInches = nearest;
            positionPointsUsed = count;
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
        return lookupAimX(rows, robotX);
    }

    /** TeleOp position-aware aim; autonomous retains the original one-argument lookup. */
    public static AimSolution lookupAimX(double robotX, double robotY) {
        AimPoint[] rows = aimSnapshot();
        AimSolution base = lookupAimX(rows, robotX);
        if (base == null) return null;
        PositionAimTable2026.Result position = PositionAimTable2026.lookup(robotX, robotY,
                x -> lookupAimX(rows, x).targetX);
        return position == null ? base : new AimSolution(position.targetX,
                base.lowerRobotX, base.upperRobotX, base.clamped, true,
                position.nearestDistanceInches, position.pointsUsed);
    }

    private static AimSolution lookupAimX(AimPoint[] rows, double robotX) {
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
            PositionAimTable2026.validateConfiguration();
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

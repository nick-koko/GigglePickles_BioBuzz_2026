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
    // Added after interpolation, so every distance strictly above the threshold gets the full bonus.
    public static double DISTANCE_RPM_BONUS_START_INCHES = 60.0;
    public static double DISTANCE_RPM_BONUS = 45.0;
    public static double ADDITIONAL_RPM_BONUS_START_INCHES = 57.0;
    public static double ADDITIONAL_RPM_BONUS = 0.0; // Last +75 above57 trial removed; retain original above60 bonus.

    public static Shot[] SHOTS = {
            // Superseded by log24 seq 3: new Shot(51.529688804791704, 2962.3078175567402, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 3, log seq 3; user delta +25 from 2937.307818
            // Superseded by log24 seq 3: new Shot(51.56777028190499, 2961.737930272624, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 6, log seq 6; accepted base RPM
            // Superseded by log27 physical volley6, log seq8; user +70 RPM: new Shot(58.16146326292729, 3094.8338853062833, 0.4, 0.4, 0.30), // practice 20261204_192202_832 TeleOp seq 10; preserve unadjusted lookup // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30.
            // Superseded by log23 seq 2: new Shot(48.47518268275882, 2992.1683612491825, 0.4, 0.5, 0.3), // 20261206_130746_133 log22 seq 1; operator +50 RPM from 2942.1683612491825
            // Superseded by log23 seq 4: new Shot(50.379386568780994, 2917.666001978452, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 8, log seq 8; accepted base RPM
            // Superseded by log23 seq 4: new Shot(50.51488952782506, 2919.9797627002313, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 1, log seq 1; accepted base RPM
            // Superseded by log22 seq 9: new Shot(43.94772765106413, 2959.290390831724, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 11, log seq 13; user delta -20 from 2979.290391; optional suggestion confirmed
            // Superseded by log22 seq 9: new Shot(44.458668350529386, 3013.050186988315, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 22, log seq 26; user delta +25 from 2988.050187; optional suggestion confirmed
            // Superseded by log22 seq 1: new Shot(48.06318346925772, 2951.3419836710314, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 7; preserve logged base pending conflicting-distance retest
            // Superseded by log22 seq 1: new Shot(48.28068483771749, 2946.4990728957173, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 5; preserve logged base pending conflicting-distance retest
            // Superseded by log22 seq 1: new Shot(48.68927428453946, 2937.401372735455, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 12, log seq 14; latest accepted base RPM
            // Disabled pending retest: new Shot(49.40315729781082, 2880.8757817696105, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 14, log seq 14; user delta -40 from 2920.875782
            // Superseded by log22 seq 5: new Shot(53.704465329685256, 3009.5680431719547, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 6, log seq 6; accepted base RPM
            // Superseded by log22 seq 5: new Shot(54.52366763615539, 3022.317637594081, 0.4, 0.5, 0.3), // deliberate 20261205_010234_278 right note 9, log seq 9; user delta -50 from 3072.317638
            // Superseded by log22 seq 7: new Shot(59.122560444798026, 3127.429187299508, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 13, log seq 15; latest accepted base RPM
            // Superseded by log22 seq 7: new Shot(59.52625634477222, 3116.4821810666785, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 9; preserve logged base pending conflicting-distance retest
            // Superseded by log22 seq 7: new Shot(59.52652616573738, 3116.474864341917, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 2; preserve logged base pending conflicting-distance retest
            // Superseded by log22 seq 7: new Shot(59.97556710705438, 3104.2982383625417, 0.4, 0.5, 0.3), // deliberate 20261205_010635_544 left note 16; preserve logged base pending conflicting-distance retest
            // Superseded by log22 seq 4: new Shot(60.328308368751486, 3094.7329671011257, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 23, log seq 27; user delta -30 from 3124.732967
            // Disabled pending retest: new Shot(63.18908601454023, 3082.455807454073, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 25, log seq 29; latest accepted base RPM
            // Disabled pending retest: new Shot(71.59839676550351, 3182.122395383681, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 2, log seq 2; latest accepted setting
            // Temporarily excluded: new Shot(64.40518410302032, 3270.0, 0.4, 0.5, 0.3), // samples (3).csv, volley 35, epoch_ms 1796355490093
    // superseded nearby tuning 20261207_173350_147: new Shot(50.57459702294631, 2992.317337487, 0.4, 0.4, 0.30), // 20261206_135559_906 log23 seq 4; operator +66 RPM from 2924.577618242645 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2990.577618242645.
    // superseded nearby tuning 20261207_173350_147: new Shot(54.154191326953786, 3047.432222698, 0.4, 0.4, 0.30), // 20261206_130746_133 log22 seq 5; operator +62.5 RPM from 3016.5673204212662 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3079.0673204212662.
    // superseded nearby tuning 20261207_173350_147: new Shot(55.05736939261411, 3047.432222698, 0.4, 0.4, 0.30), // practice 20261205_002328_267 observation 1, log seq 1; user delta -33 from 3075.552416 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3042.552416324473.
    // superseded nearby tuning 20261207_173350_147: new Shot(57.22084743226346, 3099.097055926, 0.4, 0.4, 0.30), // 20261206_155116_258 log27 physical volley9, log seq11; 4/4; preserve accepted RPM beside volley6 correction // Smooth RPM trial; previous RPM 3079.6707788338144.
    // superseded nearby tuning 20261207_173350_147: new Shot(61.413136445432116, 3133.990287598, 0.4, 0.4, 0.30), // practice 20261205_002328_267 observation 19, log seq 23; user delta -10 from 3125.000000 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3115.0.
    // superseded nearby tuning 20261207_173350_147: new Shot(69.47347185609702, 3186.229774203, 0.4, 0.4, 0.30), // deliberate 20261205_010234_278 right note 12; preserve logged base pending conflicting-distance retest // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3186.229774202586.
    // superseded nearby tuning 20261207_173350_147: new Shot(69.95245010887876, 3200.0, 0.4, 0.4, 0.30), // 20261203_194657_143_66876fd4, volley 135; previous intake/transfer/feeder: 0.4, 0.5, 0.3 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3200.0.
    // superseded practice log29: new Shot(49.931731413952974, 2992.3173374870003, 0.4, 0.4, 0.3), // tuning 20261207_173350_147 volley 3; recorded final RPM 2992.3173374870003; distance bonus removed once
            new Shot(37.75186387968104, 2981.0398475, 0.4, 0.4, 0.3), // 20261206_130746_133 log22 seq 8; operator +50 RPM from 2965.48338381613 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3015.48338381613.
            new Shot(40.346625853089925, 2981.0398475, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 12, log seq 12; accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2965.48338381613.
            new Shot(40.94115031940584, 2981.039847499, 0.4, 0.4, 0.3), // practice 20261205_002328_267 observation 9, log seq 10; latest accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2965.48338381613.
            new Shot(41.656457339589586, 2981.039847498, 0.4, 0.4, 0.3), // 20261206_130746_133 log22 seq 2; all made; preserve logged base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2965.48338381613.
            new Shot(42.935121114088446, 2981.039847498, 0.4, 0.4, 0.3), // deliberate 20261205_010234_278 right note 2; preserve logged base pending conflicting-distance retest // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2965.48338381613.
            new Shot(43.14239363461426, 2981.039847496, 0.4, 0.4, 0.3), // practice 20261204_204636_694 observation 14, log seq 16; latest accepted setting // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2965.48338381613.
            new Shot(43.42452617949866, 2981.039847495, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 11; preserve logged base pending conflicting-distance retest // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2963.3137935151462.
            new Shot(44.33187853418416, 2981.039847495, 0.4, 0.4, 0.3), // 20261206_130746_133 log22 seq 9; operator +50 RPM from 2999.70970601159 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3049.70970601159.
            new Shot(46.472394097227394, 2981.039847495, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 15, log seq 15; accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2915.4252312426083.
            new Shot(47.006963659866834, 2981.039847495, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 14, log seq 14; accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2939.422558852418.
            new Shot(47.27589916491616, 2981.039847495, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 4, log seq 4; accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2955.343145496516.
            new Shot(48.02865626370331, 2992.317337487, 0.4, 0.4, 0.3), // 20261206_135559_906 log23 seq 2; operator +33 RPM from 2978.457315048394 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3011.457315048394.
            new Shot(49.62059619635244, 3025.3173374870003, 0.4, 0.4, 0.3), // practice log29 volley 2 user requested correction
            new Shot(49.931285130855386, 3032.3173374870003, 0.4, 0.4, 0.3), // practice log29 volley 6 user requested correction
            new Shot(50.552995801008954, 2992.317337487, 0.4, 0.4, 0.3), // tuning 20261207_173350_147 volley 2; recorded final RPM 2992.317337487; distance bonus removed once
            new Shot(51.18343750499955, 2992.317337487, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 10, log seq 10; user delta +33 from 2938.462194 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2971.462194109876.
            new Shot(51.691254877589685, 2992.317337487, 0.4, 0.4, 0.3), // 20261206_143018_306 log24 seq 3; operator +40 RPM from 2959.889989851205 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2999.889989851205.
            new Shot(52.224351785328466, 2992.317337487, 0.4, 0.4, 0.3), // practice 20261204_212526_024 observation 14, log seq 14; user delta +25 from 2926.912223 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2951.912222916943.
            new Shot(52.736741126624636, 3004.908716688, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 3, log seq 3; accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 2971.4817688429666.
            new Shot(54.021508145398236, 3043.4517272513217, 0.4, 0.4, 0.3), // tuning 20261207_173350_147 volley 5; recorded final RPM 3043.4517272513217; distance bonus removed once
            new Shot(55.37244662769458, 3052.3583009874696, 0.4, 0.4, 0.3), // tuning 20261207_173350_147 volley 1; recorded final RPM 3052.3583009874696; distance bonus removed once
            new Shot(55.97898837488546, 3061.841284205, 0.4, 0.4, 0.3), // practice 20261205_002328_267 observation 4, log seq 4; user delta -15 from 3072.321826 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3057.321825508647.
            new Shot(56.68452237280737, 3083.007304142, 0.4, 0.4, 0.3), // deliberate 20261205_010234_278 right note 13, log seq 13; user delta +30 from 3041.025003 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3071.02500261437.
            new Shot(57.55303232780447, 3100.0, 0.4, 0.4, 0.3), // tuning 20261207_173350_147 volley 16; recorded final RPM 3100.0; distance bonus removed once
            new Shot(58.09957637700005, 3125.458924268, 0.4, 0.4, 0.3), // 20261206_155116_258 log27 physical volley6, log seq8; user +70 RPM // Smooth RPM trial; previous RPM 3163.836243750642.
            new Shot(58.7432372477724, 3125.458924268, 0.4, 0.4, 0.3), // deliberate 20261205_010234_278 right note 10, log seq 10; accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3114.5662922705806.
            new Shot(58.82646401936381, 3125.458924268, 0.4, 0.4, 0.3), // deliberate 20261205_010234_278 right note 5, log seq 5; accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3124.5149471868467.
            new Shot(59.573881547258445, 3133.990287598, 0.4, 0.4, 0.3), // 20261206_130746_133 log22 seq 7; operator +62.5 RPM from 3115.190730277879 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3177.690730277879.
            new Shot(60.77092196880092, 3133.990287598, 0.4, 0.4, 0.3), // 20261206_130746_133 log22 seq 4; operator +62.5 RPM from 3103.0019864844908 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3165.5019864844908.
            new Shot(61.21779196385311, 3105.0, 0.4, 0.4, 0.3), // tuning 20261207_173350_147 volley 23; recorded final RPM 3150.0; distance bonus removed once
            new Shot(62.68888795182706, 3133.990287598, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 7, log seq 7; user delta +50 from 3111.829633 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3161.8296326710483.
            new Shot(63.71856736787512, 3133.990287598, 0.4, 0.4, 0.3), // practice 20261205_002328_267 observation 26, log seq 30; latest accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3109.439765626313.
            new Shot(64.58204863236064, 3133.990287598, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 17, log seq 17; accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3106.2857235651854.
            new Shot(64.96525838892565, 3135.0, 0.4, 0.4, 0.3), // tuning 20261207_173350_147 volley 32; recorded final RPM 3180.0; distance bonus removed once
            new Shot(65.41655220293671, 3133.990287598, 0.4, 0.4, 0.3), // practice 20261205_002328_267 observation 8, log seq 9; latest accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3103.237528462392.
            new Shot(65.96165158777193, 3133.990287598, 0.4, 0.4, 0.3), // practice 20261204_212526_024 observation 6, log seq 6; latest accepted setting // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3106.893480996421.
            new Shot(65.96474877521202, 3133.990287598, 0.4, 0.4, 0.3), // practice 20261204_204636_694 observation 21, log seq 24; user delta -40 from 3146.914254 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3106.91425366758.
            new Shot(66.60118021896085, 3133.990287598, 0.4, 0.4, 0.3), // deliberate 20261205_010234_278 right note 11, log seq 11; accepted base RPM // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3132.8286082070863.
            new Shot(67.68895111159445, 3166.4908633083223, 0.4, 0.4, 0.3), // tuning 20261207_173350_147 volley 35; recorded final RPM 3211.4908633083223; distance bonus removed once
            new Shot(68.18033063220805, 3181.172371538, 0.4, 0.4, 0.3), // practice 20261205_002328_267 observation 10, log seq 11; user delta +30 from 3160.301572 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3190.301572055513.
            new Shot(68.72751355782286, 3181.172371538, 0.4, 0.4, 0.3), // practice 20261204_182355_304 TeleOp seq 13; user correction, previous 3179.784094 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3164.7840944811514.
            new Shot(69.07959808658627, 3181.172371538, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 8; preserve logged base pending conflicting-distance retest // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3174.9062314105236.
            new Shot(69.7785425727848, 3230.0, 0.4, 0.4, 0.3), // tuning 20261207_173350_147 volley 54; recorded final RPM 3275.0; distance bonus removed once
            new Shot(70.16010490345448, 3230.0, 0.4000000000000001, 0.4000000000000001, 0.3), // tuning 20261207_173350_147 volley 58; recorded final RPM 3275.0; distance bonus removed once
            new Shot(71.07771220328458, 3220.540936211, 0.4, 0.4, 0.3), // deliberate 20261205_010635_544 left note 1, log seq 1; user delta +30 from 3195.739009 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3225.7390087763097.
            new Shot(73.51396756193203, 3220.540936211, 0.4, 0.4, 0.3), // practice 20261204_212526_024 observation 10, log seq 10; user delta +33 from 3199.360974 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3232.3609737179263.
            new Shot(74.31228330681607, 3220.540936211, 0.4, 0.4, 0.3), // practice 20261204_204636_694 observation 9, log seq 11; user delta -15 from 3200.000000 // Keep log25 feed pace; prior trial 0.40/0.40/0.28; earlier 0.40/0.50/0.30. // Smooth RPM trial; previous RPM 3185.0.
    };

    // Applied only by mapped TeleOp volleys starting with exactly one tracked ball.
    public static boolean ENABLE_SINGLE_BALL_FEEDER_OVERRIDE = true;
    public static double SINGLE_BALL_FEEDER_POWER = 0.60;
    public static double SINGLE_BALL_RPM_BONUS = 25.0;

    // Live stationary tuning overrides, not measured calibration rows. Panels edits are temporary;
    // copy successful results into AIM_POINTS/SHOTS in source to retain them after restart.
    public static boolean TUNING_MODE = false;
    // Automatic TeleOp aim only, applied after final map constraints. Time starts at Play.
    public static double TELEOP_MAP_AIM_X_OFFSET_INCHES = -0.5;
    public static boolean ENABLE_ELAPSED_AIM_X_OFFSET = false;
    public static double ELAPSED_AIM_X_OFFSET_INCHES = -7.5; // With constant -0.5: total -8.0 at two minutes.
    public static double ELAPSED_AIM_RAMP_SECONDS = 120.0;

    public static double teleopAimXOffset(double elapsedSeconds) {
        requireFinite(elapsedSeconds,"elapsedSeconds");
        return TELEOP_MAP_AIM_X_OFFSET_INCHES + (ENABLE_ELAPSED_AIM_X_OFFSET
                ? ELAPSED_AIM_X_OFFSET_INCHES*Math.max(0,Math.min(1,elapsedSeconds/ELAPSED_AIM_RAMP_SECONDS)) : 0);
    }
    public static boolean TUNING_FOLLOW_CALCULATED = true;
    // Increment to release all edited fields and resume following the automatic calculation.
    public static int TUNING_RESET_REQUEST_ID = 0;
    // Change this number in Panels (1, 2, 3...) or press GP2 Y to keep the last completed tuning volley.
    // A normal Panels Save only applies settings; this explicit request keeps a calibration sample.
    public static int CAPTURE_REQUEST_ID = 0;
    public static double TUNING_TARGET_X = 58.5;
    public static double TUNING_TARGET_Y = 84.0;
    public static double TUNING_FLYWHEEL_RPM = 3175.0;
    public static double TUNING_INTAKE_POWER = 0.40; // Previously 0.50
    public static double TUNING_TRANSFER_POWER = 0.40; // Previously 0.50
    public static double TUNING_FEEDER_POWER = 0.30; // Keep log25 feed pace; prior trial 0.28 (original capture 0.66)

    public static boolean POSITION_RPM_TRIMS_ENABLED = true;
    public static boolean ENABLE_UPPER_LOCAL_RPM_TRIM = true;
    public static double UPPER_LOCAL_RPM_ROBOT_X = 37.5898;
    public static double UPPER_LOCAL_RPM_ROBOT_Y = 131.7383;
    public static double UPPER_LOCAL_RPM_RADIUS_INCHES = 6.0;
    public static double UPPER_LOCAL_RPM_TRIM = 50.0;
    public static boolean ENABLE_UPPER_LEFT_LOCAL_RPM_TRIM = true;
    public static double UPPER_LEFT_LOCAL_RPM_ROBOT_X = 17.989;
    public static double UPPER_LEFT_LOCAL_RPM_ROBOT_Y = 131.58;
    public static double UPPER_LEFT_LOCAL_RPM_RADIUS_INCHES = 6.0;
    public static double UPPER_LEFT_LOCAL_RPM_TRIM = 50.0;
    public static boolean ENABLE_LOWER_LOCAL_RPM_TRIMS = true;
    public static double LOWER_CENTER_LOCAL_RPM_X = 62.665;
    public static double LOWER_CENTER_LOCAL_RPM_Y = 8.035;
    // Net +40 versus the prior map: +30 from the valley repair and +10 locally.
    public static double LOWER_CENTER_LOCAL_RPM_TRIM = 10.0;
    public static double LOWER_RIGHT_LOCAL_RPM_X = 92.9981;
    public static double LOWER_RIGHT_LOCAL_RPM_Y = 14.6821;
    public static double LOWER_RIGHT_LOCAL_RPM_TRIM = 50.0;
    public static double LOWER_LOCAL_RPM_RADIUS_INCHES = 6.0;

    public static double lowerLocalRpmCorrection(double x,double y) {
        if(!ENABLED || !POSITION_RPM_TRIMS_ENABLED || !ENABLE_LOWER_LOCAL_RPM_TRIMS
                || !Double.isFinite(x) || !Double.isFinite(y) || x<0 || x>144 || y<0 || y>=72)return 0;
        double center=Math.max(0,Math.min(1,1-Math.hypot(x-LOWER_CENTER_LOCAL_RPM_X,y-LOWER_CENTER_LOCAL_RPM_Y)/LOWER_LOCAL_RPM_RADIUS_INCHES));
        double right=Math.max(0,Math.min(1,1-Math.hypot(x-LOWER_RIGHT_LOCAL_RPM_X,y-LOWER_RIGHT_LOCAL_RPM_Y)/LOWER_LOCAL_RPM_RADIUS_INCHES));
        return LOWER_CENTER_LOCAL_RPM_TRIM*center*center*(3-2*center)
                +LOWER_RIGHT_LOCAL_RPM_TRIM*right*right*(3-2*right);
    }

    public static double upperLeftLocalRpmCorrection(double x,double y) {
        if(!ENABLED || !POSITION_RPM_TRIMS_ENABLED || !ENABLE_UPPER_LEFT_LOCAL_RPM_TRIM
                || !Double.isFinite(x) || !Double.isFinite(y) || x<0 || x>144 || y<=72 || y>144)return 0;
        double t=Math.max(0,Math.min(1,1-Math.hypot(x-UPPER_LEFT_LOCAL_RPM_ROBOT_X,y-UPPER_LEFT_LOCAL_RPM_ROBOT_Y)/UPPER_LEFT_LOCAL_RPM_RADIUS_INCHES));
        return UPPER_LEFT_LOCAL_RPM_TRIM*t*t*(3-2*t);
    }

    /** Add to the existing profile without diluting it against older nearby samples. */
    public static double upperLocalRpmCorrection(double x,double y) {
        if(!ENABLED || !POSITION_RPM_TRIMS_ENABLED || !ENABLE_UPPER_LOCAL_RPM_TRIM
                || !Double.isFinite(x) || !Double.isFinite(y) || x<0 || x>144 || y<=72 || y>144)return 0;
        double t=Math.max(0,Math.min(1,1-Math.hypot(x-UPPER_LOCAL_RPM_ROBOT_X,y-UPPER_LOCAL_RPM_ROBOT_Y)/UPPER_LOCAL_RPM_RADIUS_INCHES));
        return UPPER_LOCAL_RPM_TRIM*t*t*(3-2*t);
    }
    public static final class PositionRpmTrim {
        public final double robotX, robotY, deltaRpm, radius, confidence;
        public PositionRpmTrim(double x,double y,double rpm,double radius) {
            this(x,y,rpm,radius,1.0);
        }
        public PositionRpmTrim(double x,double y,double rpm,double radius,double confidence) {
            robotX=x;robotY=y;deltaRpm=rpm;this.radius=radius;this.confidence=confidence;
        }
    }
    public static PositionRpmTrim[] POSITION_RPM_TRIMS = {
            new PositionRpmTrim(88.79484882504921, 20.060580997016487, 50.0, 2.0, 4.0), // log34 note18 seq21; side-specific RPM trial
            new PositionRpmTrim(86.23393862266241, 18.884743517778052, 50.0, 2.0, 4.0), // log34 note19 seq22; side-specific RPM trial
            new PositionRpmTrim(101.95402851254921, 18.892411359651824, 50.0, 2.0, 4.0), // log34 note20 seq23; side-specific RPM trial
            new PositionRpmTrim(39.142809289646905, 130.41644239050197, 20.0, 2.0, 4.0), // log35 note2 seq2; side-specific RPM trial
            // Retired log35 note4: -50 RPM at (19.5785,129.3853), superseded by the new smooth upper-left trial.
            new PositionRpmTrim(82.65580785556104, 131.33489173228347, 50.0, 2.0, 4.0), // log35 note8 seq8; side-specific RPM trial
            new PositionRpmTrim(47.083168330155026, 125.09175458292323, 33.0, 2.0, 4.0), // log35 note12 seq12; side-specific RPM trial

            new PositionRpmTrim(60.4657607191191, 129.0197081077756, 33.0, 2.0, 1.0), // log32 volley 4
            new PositionRpmTrim(56.35157787893701, 12.91562658595288, 33.0, 2.0, 1.0), // log32 volley 18
            new PositionRpmTrim(34.34949980007382, 10.644363042876476, 0.0, 2.0, 4.0), // protected log34 note1; successful tested setting
            new PositionRpmTrim(108.01429087721458, 7.101740198811208, 0.0, 2.0, 4.0), // protected log34 note4; successful tested setting
            new PositionRpmTrim(77.07767997201033, 10.12177474855438, 0.0, 2.0, 4.0), // protected log34 note5; successful tested setting
            new PositionRpmTrim(42.35823503629429, 10.909595639686886, 0.0, 2.0, 4.0), // protected log34 note6; successful tested setting
            new PositionRpmTrim(81.52116910679135, 10.597429650975023, 0.0, 2.0, 4.0), // protected log34 note7; successful tested setting
            new PositionRpmTrim(32.67977016178642, 9.557969701571729, 0.0, 2.0, 4.0), // protected log34 note8; successful tested setting
            new PositionRpmTrim(93.83378637118602, 14.537460447296382, 0.0, 2.0, 4.0), // protected log34 note10; successful tested setting
            new PositionRpmTrim(91.92237673781989, 17.58979496993418, 0.0, 2.0, 4.0), // protected log34 note12; successful tested setting
            new PositionRpmTrim(37.22924900805856, 15.990581362266239, 0.0, 2.0, 4.0), // protected log34 note14; successful tested setting
            new PositionRpmTrim(22.613835372324065, 17.992975430225766, 0.0, 2.0, 4.0), // protected log34 note17; successful tested setting
            new PositionRpmTrim(62.63585849071112, 130.27021753506398, 0.0, 2.0, 4.0), // protected log35 note1; successful tested setting
            new PositionRpmTrim(38.550585649144935, 130.79218826894686, 0.0, 2.0, 4.0), // protected log35 note3; successful tested setting
            new PositionRpmTrim(26.681934266578494, 126.7089170921506, 0.0, 2.0, 4.0), // protected log35 note6; successful tested setting
            new PositionRpmTrim(76.78416815329724, 128.1537201648622, 0.0, 2.0, 4.0), // protected log35 note7; successful tested setting
            new PositionRpmTrim(84.75368710014764, 126.16635780634843, 0.0, 2.0, 4.0), // protected log35 note9; successful tested setting
            new PositionRpmTrim(107.45690052903544, 126.53559647207186, 0.0, 2.0, 4.0), // protected log35 note10; successful tested setting
            new PositionRpmTrim(100.09973240649607, 126.92307840182087, 0.0, 2.0, 4.0), // protected log35 note11; successful tested setting
            new PositionRpmTrim(31.96845347487082, 131.2087171659695, 0.0, 2.0, 4.0), // protected log35 note13; successful tested setting
            new PositionRpmTrim(63.44835176242618, 127.85974217212107, 0.0, 2.0, 4.0), // protected log35 note14; successful tested setting
            new PositionRpmTrim(42.26789819912647, 127.30824387918308, 0.0, 2.0, 4.0), // protected log35 note17; successful tested setting
    };

    private static PositionRpmTrim[] validatedPositionRpmTrims() {
        if(!POSITION_RPM_TRIMS_ENABLED)return new PositionRpmTrim[0];
        if(POSITION_RPM_TRIMS==null)throw new IllegalArgumentException("POSITION_RPM_TRIMS must be an array");
        PositionRpmTrim[] points=POSITION_RPM_TRIMS.clone();
        for(PositionRpmTrim p:points)if(p==null || !Double.isFinite(p.robotX)||!Double.isFinite(p.robotY)
                ||p.robotX<0||p.robotX>144||p.robotY<0||p.robotY>144
                ||!Double.isFinite(p.confidence)||p.confidence<=0||!Double.isFinite(p.deltaRpm)||!Double.isFinite(p.radius)||p.radius<=0)
            throw new IllegalArgumentException("Position RPM trims need finite field coordinates, RPM and positive radius");
        return points;
    }
    public static double lookupPositionRpmTrim(double x,double y) {
        return lookupRecordedPositionRpmTrim(x,y)+upperLocalRpmCorrection(x,y)+upperLeftLocalRpmCorrection(x,y)
                +lowerLocalRpmCorrection(x,y);
    }
    private static double lookupRecordedPositionRpmTrim(double x,double y) {
        if(!ENABLED||!Double.isFinite(x)||!Double.isFinite(y))return 0;
        PositionRpmTrim[] points=validatedPositionRpmTrims();
        double nearest=Double.POSITIVE_INFINITY;
        for(PositionRpmTrim p:points) {
            double d=Math.hypot(x-p.robotX,y-p.robotY);
            if(d>=p.radius)continue;
            if(d==0)return p.deltaRpm;
            nearest=Math.min(nearest,d);
        }
        if(!Double.isFinite(nearest))return 0;
        double sum=0,weighted=0,coverage=0;
        for(PositionRpmTrim p:points) {
            double d=Math.hypot(x-p.robotX,y-p.robotY),ratio=d/p.radius;
            if(ratio>=1)continue;
            double radial=1-ratio*ratio;radial*=radial;
            coverage=Math.max(coverage,radial);
            double relative=nearest/d,weight=radial*relative*relative*p.confidence;
            sum+=weight;weighted+=weight*p.deltaRpm;
        }
        return sum==0?0:coverage*weighted/sum;
    }

    private static final boolean[] tuningPinned = new boolean[6];
    private static double[] tuningPublished;
    private static int tuningResetSeen;
    private static boolean tuningVolleyActive;
    public static void setTuningVolleyActive(boolean active) { tuningVolleyActive=active; }

    /** Reset per OpMode Init or when automatic mode resumes. Numeric fields seed on the next calculation. */
    public static void resetTuningOverrides() {
        java.util.Arrays.fill(tuningPinned,false);
        tuningPublished=null;
        tuningResetSeen=TUNING_RESET_REQUEST_ID;
    }

    /** RPM, final aim X/Y, intake, transfer, feeder. Only edited fields latch; untouched fields follow. */
    public static double[] resolveTuning(double rpm,double x,double y,double intake,double transfer,double feeder) {
        if (tuningResetSeen!=TUNING_RESET_REQUEST_ID) resetTuningOverrides();
        double[] edits={TUNING_FLYWHEEL_RPM,TUNING_TARGET_X,TUNING_TARGET_Y,
                TUNING_INTAKE_POWER,TUNING_TRANSFER_POWER,TUNING_FEEDER_POWER};
        if (!TUNING_FOLLOW_CALCULATED) { tuningPublished=null; return edits; }
        double[] automatic={rpm,x,y,intake,transfer,feeder};
        for(int i=0;i<automatic.length;i++) {
            if(tuningPublished!=null && Double.compare(edits[i],tuningPublished[i])!=0) tuningPinned[i]=true;
            if(tuningPinned[i]) automatic[i]=edits[i];
            else if(tuningVolleyActive && tuningPublished!=null) automatic[i]=tuningPublished[i];
        }
        TUNING_FLYWHEEL_RPM=automatic[0];TUNING_TARGET_X=automatic[1];TUNING_TARGET_Y=automatic[2];
        TUNING_INTAKE_POWER=automatic[3];TUNING_TRANSFER_POWER=automatic[4];TUNING_FEEDER_POWER=automatic[5];
        tuningPublished=automatic.clone();
        return automatic;
    }

    public static String tuningOverrideStatus() {
        if(!TUNING_FOLLOW_CALCULATED)return "ALL MANUAL";
        String[] names={"RPM","X","Y","INTAKE","TRANSFER","FEEDER"};
        StringBuilder status=new StringBuilder();
        for(int i=0;i<names.length;i++)if(tuningPinned[i]){if(status.length()>0)status.append(", ");status.append(names[i]);}
        return status.length()==0?"NONE (following calculated settings)":status.toString();
    }


    /** TeleOp RPM only. SHOTS still owns shared feed powers and autonomous calibration. */
    public static boolean ENABLE_SIDE_RPM_CURVES = true;
    public static double RPM_FIELD_Y_SPLIT_INCHES = 72.0;
    public static final class RpmPoint {
        public final double distanceInches, flywheelRpm;
        public RpmPoint(double distanceInches, double flywheelRpm) {
            this.distanceInches = distanceInches; this.flywheelRpm = flywheelRpm;
        }
    }
    // Base RPM before existing distance bonuses. Independent arrays: edit only the intended side.
    // Dec 11: raised the old valleys to at most 10 RPM below their preceding peaks.
    public static RpmPoint[] UPPER_RPM_POINTS = {
            new RpmPoint(37.75186387968104, 2981.0398475),
            new RpmPoint(40.346625853089925, 2981.0398475),
            new RpmPoint(40.94115031940584, 2981.039847499),
            new RpmPoint(41.656457339589586, 2981.039847498),
            new RpmPoint(42.935121114088446, 2981.039847498),
            new RpmPoint(43.14239363461426, 2981.039847496),
            new RpmPoint(43.42452617949866, 2981.039847495),
            new RpmPoint(44.33187853418416, 2981.039847495),
            new RpmPoint(46.472394097227394, 2981.039847495),
            new RpmPoint(47.006963659866834, 2981.039847495),
            new RpmPoint(47.27589916491616, 2981.039847495),
            new RpmPoint(48.02865626370331, 2992.317337487),
            new RpmPoint(49.62059619635244, 3025.3173374870003),
            new RpmPoint(49.931285130855386, 3032.3173374870003),
            new RpmPoint(50.552995801008954, 3022.3173374870003),
            new RpmPoint(51.18343750499955, 3022.3173374870003),
            new RpmPoint(51.691254877589685, 3022.3173374870003),
            new RpmPoint(52.224351785328466, 3022.3173374870003),
            new RpmPoint(52.736741126624636, 3022.3173374870003),
            new RpmPoint(54.021508145398236, 3043.4517272513217),
            new RpmPoint(55.37244662769458, 3052.3583009874696),
            new RpmPoint(55.97898837488546, 3061.841284205),
            new RpmPoint(56.68452237280737, 3083.007304142),
            new RpmPoint(57.55303232780447, 3100.0),
            new RpmPoint(58.09957637700005, 3125.458924268),
            new RpmPoint(58.7432372477724, 3125.458924268),
            new RpmPoint(58.82646401936381, 3125.458924268),
            new RpmPoint(59.573881547258445, 3133.990287598),
            new RpmPoint(60.77092196880092, 3133.990287598),
            new RpmPoint(61.21779196385311, 3123.990287598),
            new RpmPoint(62.68888795182706, 3133.990287598),
            new RpmPoint(63.71856736787512, 3133.990287598),
            new RpmPoint(64.58204863236064, 3133.990287598),
            new RpmPoint(64.96525838892565, 3135.0),
            new RpmPoint(65.41655220293671, 3133.990287598),
            new RpmPoint(65.96165158777193, 3133.990287598),
            new RpmPoint(65.96474877521202, 3133.990287598),
            new RpmPoint(66.60118021896085, 3133.990287598),
            new RpmPoint(67.68895111159445, 3166.4908633083223),
            new RpmPoint(68.18033063220805, 3181.172371538),
            new RpmPoint(68.72751355782286, 3181.172371538),
            new RpmPoint(69.07959808658627, 3181.172371538),
            new RpmPoint(69.7785425727848, 3230.0),
            new RpmPoint(70.16010490345448, 3230.0),
            new RpmPoint(71.07771220328458, 3220.540936211),
            new RpmPoint(73.51396756193203, 3220.540936211),
            new RpmPoint(74.31228330681607, 3220.540936211),
    };
    // Log33 trial: -20 RPM at57..61in; fade to unchanged at55/63in.
    public static RpmPoint[] LOWER_RPM_POINTS = {
            new RpmPoint(37.75186387968104, 2981.0398475), // previous base 2981.0398475
            new RpmPoint(40.346625853089925, 2981.0398475), // previous base 2981.0398475
            new RpmPoint(40.94115031940584, 2981.039847499), // previous base 2981.039847499
            new RpmPoint(41.656457339589586, 2981.039847498), // previous base 2981.039847498
            new RpmPoint(42.935121114088446, 2981.039847498), // previous base 2981.039847498
            new RpmPoint(43.14239363461426, 2981.039847496), // previous base 2981.039847496
            new RpmPoint(43.42452617949866, 2981.039847495), // previous base 2981.039847495
            new RpmPoint(44.33187853418416, 2981.039847495), // previous base 2981.039847495
            new RpmPoint(46.472394097227394, 2981.039847495), // previous base 2981.039847495
            new RpmPoint(47.006963659866834, 2981.039847495), // previous base 2981.039847495
            new RpmPoint(47.27589916491616, 2981.039847495), // previous base 2981.039847495
            new RpmPoint(48.02865626370331, 2992.317337487), // previous base 2992.317337487
            new RpmPoint(49.62059619635244, 3025.3173374870003), // previous base 3025.3173374870003
            new RpmPoint(49.931285130855386, 3032.3173374870003), // previous base 3032.3173374870003
            new RpmPoint(50.552995801008954, 3022.3173374870003), // previous base 2992.317337487
            new RpmPoint(51.18343750499955, 3022.3173374870003), // previous base 2992.317337487
            new RpmPoint(51.691254877589685, 3022.3173374870003), // previous base 2992.317337487
            new RpmPoint(52.224351785328466, 3022.3173374870003), // previous base 2992.317337487
            new RpmPoint(52.736741126624636, 3022.3173374870003), // previous base 3004.908716688
            new RpmPoint(54.021508145398236, 3043.4517272513217), // previous base 3043.4517272513217
            new RpmPoint(55.0, 3049.902805496141), // previous base 3049.902805496141
            new RpmPoint(55.37244662769458, 3048.633834710524), // previous base 3052.3583009874696
            new RpmPoint(55.97898837488546, 3052.0514004561455), // previous base 3061.841284205
            new RpmPoint(56.68452237280737, 3066.1620804139266), // previous base 3083.007304142
            new RpmPoint(57.0, 3069.1797323773285), // previous base 3089.1797323773285
            new RpmPoint(57.55303232780447, 3080.0), // previous base 3100.0
            new RpmPoint(58.09957637700005, 3105.458924268), // previous base 3125.458924268
            new RpmPoint(58.7432372477724, 3105.458924268), // previous base 3125.458924268
            new RpmPoint(58.82646401936381, 3105.458924268), // previous base 3125.458924268
            new RpmPoint(59.573881547258445, 3113.990287598), // previous base 3133.990287598
            new RpmPoint(60.77092196880092, 3113.990287598), // previous base 3133.990287598
            new RpmPoint(61.0, 3103.990287598), // previous base 3119.1290570826923
            new RpmPoint(61.21779196385311, 3103.990287598), // previous base 3105.0
            new RpmPoint(62.68888795182706, 3130.8791671162708), // previous base 3133.990287598
            new RpmPoint(63.0, 3133.990287598), // previous base 3133.990287598
            new RpmPoint(63.71856736787512, 3133.990287598), // previous base 3133.990287598
            new RpmPoint(64.58204863236064, 3133.990287598), // previous base 3133.990287598
            new RpmPoint(64.96525838892565, 3135.0), // previous base 3135.0
            new RpmPoint(65.41655220293671, 3133.990287598), // previous base 3133.990287598
            new RpmPoint(65.96165158777193, 3133.990287598), // previous base 3133.990287598
            new RpmPoint(65.96474877521202, 3133.990287598), // previous base 3133.990287598
            new RpmPoint(66.60118021896085, 3133.990287598), // previous base 3133.990287598
            new RpmPoint(67.68895111159445, 3166.4908633083223), // previous base 3166.4908633083223
            new RpmPoint(68.18033063220805, 3181.172371538), // previous base 3181.172371538
            new RpmPoint(68.72751355782286, 3181.172371538), // previous base 3181.172371538
            new RpmPoint(69.07959808658627, 3181.172371538), // previous base 3181.172371538
            new RpmPoint(69.7785425727848, 3230.0), // previous base 3230.0
            new RpmPoint(70.16010490345448, 3230.0), // previous base 3230.0
            new RpmPoint(71.07771220328458, 3220.540936211), // previous base 3220.540936211
            new RpmPoint(73.51396756193203, 3220.540936211), // previous base 3220.540936211
            new RpmPoint(74.31228330681607, 3220.540936211), // previous base 3220.540936211
    };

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
        private Solution(Solution feed, double rpm) {
            flywheelRpm = rpm; intakePower = feed.intakePower; transferPower = feed.transferPower;
            feederPower = feed.feederPower; lowerDistanceInches = feed.lowerDistanceInches;
            upperDistanceInches = feed.upperDistanceInches; clamped = feed.clamped;
        }
        private Solution(Shot low, Shot high, double fraction, boolean clamped, double requestedDistance) {
            flywheelRpm = interpolate(low.flywheelRpm, high.flywheelRpm, fraction)
                    + (requestedDistance > DISTANCE_RPM_BONUS_START_INCHES ? DISTANCE_RPM_BONUS : 0)
                    + (requestedDistance > ADDITIONAL_RPM_BONUS_START_INCHES ? ADDITIONAL_RPM_BONUS : 0);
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
        validateDistanceBonus();
        Shot[] rows = shotSnapshot();
        if (rows.length == 0 || !Double.isFinite(distanceInches) || distanceInches < 0) return null;
        if (distanceInches <= rows[0].distanceInches)
            return new Solution(rows[0], rows[0], 0, distanceInches < rows[0].distanceInches, distanceInches);
        for (int i = 1; i < rows.length; i++) {
            if (distanceInches == rows[i].distanceInches)
                return new Solution(rows[i], rows[i], 0, false, distanceInches);
            if (distanceInches < rows[i].distanceInches) {
                double fraction = (distanceInches - rows[i - 1].distanceInches)
                        / (rows[i].distanceInches - rows[i - 1].distanceInches);
                return new Solution(rows[i - 1], rows[i], fraction, false, distanceInches);
            }
        }
        Shot last = rows[rows.length - 1];
        return new Solution(last, last, 0, true, distanceInches);
    }

    /** TeleOp only; physical Y chooses an independent RPM curve, never folded/mirrored. */
    public static Solution lookupDistance(double distanceInches, double robotY) {
        Solution shared = lookupDistance(distanceInches);
        if (!ENABLE_SIDE_RPM_CURVES || shared == null) return shared;
        if (!Double.isFinite(robotY)) return null;
        validateSideSplit();
        RpmPoint[] points = rpmSnapshot(robotY > RPM_FIELD_Y_SPLIT_INCHES ? UPPER_RPM_POINTS : LOWER_RPM_POINTS);
        double rpm = points[points.length-1].flywheelRpm;
        if (distanceInches <= points[0].distanceInches) rpm = points[0].flywheelRpm;
        else for (int i=1;i<points.length;i++) if(distanceInches <= points[i].distanceInches) {
            RpmPoint a=points[i-1], b=points[i];
            rpm=interpolate(a.flywheelRpm,b.flywheelRpm,(distanceInches-a.distanceInches)/(b.distanceInches-a.distanceInches));
            break;
        }
        rpm += (distanceInches > DISTANCE_RPM_BONUS_START_INCHES ? DISTANCE_RPM_BONUS : 0)
                + (distanceInches > ADDITIONAL_RPM_BONUS_START_INCHES ? ADDITIONAL_RPM_BONUS : 0);
        return new Solution(shared,rpm);
    }

    private static void validateSideSplit() {
        if (!Double.isFinite(RPM_FIELD_Y_SPLIT_INCHES) || RPM_FIELD_Y_SPLIT_INCHES<=0 || RPM_FIELD_Y_SPLIT_INCHES>=144)
            throw new IllegalArgumentException("RPM field Y split must be inside the144-inch field");
    }
    private static RpmPoint[] rpmSnapshot(RpmPoint[] selected) {
        if(selected==null || selected.length==0) throw new IllegalArgumentException("Selected side RPM curve must contain rows");
        RpmPoint[] points=selected.clone();
        for(int i=0;i<points.length;i++) {
            RpmPoint p=points[i];
            if(p==null || !Double.isFinite(p.distanceInches) || p.distanceInches<0
                    || !Double.isFinite(p.flywheelRpm) || p.flywheelRpm<=0
                    || (i>0 && p.distanceInches<=points[i-1].distanceInches))
                throw new IllegalArgumentException("Invalid or unsorted side RPM row "+i);
        }
        return points;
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
        double[] lowerLocal={LOWER_CENTER_LOCAL_RPM_X,LOWER_CENTER_LOCAL_RPM_Y,LOWER_CENTER_LOCAL_RPM_TRIM,
                LOWER_RIGHT_LOCAL_RPM_X,LOWER_RIGHT_LOCAL_RPM_Y,LOWER_RIGHT_LOCAL_RPM_TRIM,LOWER_LOCAL_RPM_RADIUS_INCHES};
        for(double v:lowerLocal)requireFinite(v,"lower local RPM setting");
        if(LOWER_CENTER_LOCAL_RPM_X<0 || LOWER_CENTER_LOCAL_RPM_X>144
                || LOWER_RIGHT_LOCAL_RPM_X<0 || LOWER_RIGHT_LOCAL_RPM_X>144
                || LOWER_CENTER_LOCAL_RPM_Y<0 || LOWER_CENTER_LOCAL_RPM_Y>=72
                || LOWER_RIGHT_LOCAL_RPM_Y<0 || LOWER_RIGHT_LOCAL_RPM_Y>=72
                || LOWER_LOCAL_RPM_RADIUS_INCHES<=0)
            throw new IllegalArgumentException("Lower RPM trims need lower-field centers and positive radius");
        requireFinite(UPPER_LEFT_LOCAL_RPM_ROBOT_X,"UPPER_LEFT_LOCAL_RPM_ROBOT_X");
        requireFinite(UPPER_LEFT_LOCAL_RPM_ROBOT_Y,"UPPER_LEFT_LOCAL_RPM_ROBOT_Y");
        requireFinite(UPPER_LEFT_LOCAL_RPM_RADIUS_INCHES,"UPPER_LEFT_LOCAL_RPM_RADIUS_INCHES");
        requireFinite(UPPER_LEFT_LOCAL_RPM_TRIM,"UPPER_LEFT_LOCAL_RPM_TRIM");
        if(UPPER_LEFT_LOCAL_RPM_ROBOT_X<0 || UPPER_LEFT_LOCAL_RPM_ROBOT_X>144 || UPPER_LEFT_LOCAL_RPM_ROBOT_Y<=72
                || UPPER_LEFT_LOCAL_RPM_ROBOT_Y>144 || UPPER_LEFT_LOCAL_RPM_RADIUS_INCHES<=0)
            throw new IllegalArgumentException("Upper-left local RPM trim needs an upper-field center and positive radius");
        requireFinite(UPPER_LOCAL_RPM_ROBOT_X,"UPPER_LOCAL_RPM_ROBOT_X");
        requireFinite(UPPER_LOCAL_RPM_ROBOT_Y,"UPPER_LOCAL_RPM_ROBOT_Y");
        requireFinite(UPPER_LOCAL_RPM_RADIUS_INCHES,"UPPER_LOCAL_RPM_RADIUS_INCHES");
        requireFinite(UPPER_LOCAL_RPM_TRIM,"UPPER_LOCAL_RPM_TRIM");
        if(UPPER_LOCAL_RPM_ROBOT_X<0 || UPPER_LOCAL_RPM_ROBOT_X>144 || UPPER_LOCAL_RPM_ROBOT_Y<=72
                || UPPER_LOCAL_RPM_ROBOT_Y>144 || UPPER_LOCAL_RPM_RADIUS_INCHES<=0)
            throw new IllegalArgumentException("Upper local RPM trim needs an upper-field center and positive radius");
        requireFinite(TELEOP_MAP_AIM_X_OFFSET_INCHES,"TELEOP_MAP_AIM_X_OFFSET_INCHES");
        requireFinite(ELAPSED_AIM_X_OFFSET_INCHES,"ELAPSED_AIM_X_OFFSET_INCHES");
        requireFinite(ELAPSED_AIM_RAMP_SECONDS,"ELAPSED_AIM_RAMP_SECONDS");
        if(ELAPSED_AIM_RAMP_SECONDS<=0)throw new IllegalArgumentException("ELAPSED_AIM_RAMP_SECONDS must be positive");
        requireFinite(SINGLE_BALL_RPM_BONUS,"SINGLE_BALL_RPM_BONUS");
        if(SINGLE_BALL_RPM_BONUS<0) throw new IllegalArgumentException("SINGLE_BALL_RPM_BONUS must be nonnegative");
        if (ENABLED) {
            if (ENABLE_SIDE_RPM_CURVES) {
                validateSideSplit(); rpmSnapshot(UPPER_RPM_POINTS); rpmSnapshot(LOWER_RPM_POINTS);
            }
            validatedPositionRpmTrims();
            validateMapConfiguration();
            PositionAimTable2026.validateConfiguration();
            requireFinite(SINGLE_BALL_FEEDER_POWER, "SINGLE_BALL_FEEDER_POWER");
            if (SINGLE_BALL_FEEDER_POWER < 0 || SINGLE_BALL_FEEDER_POWER > 1)
                throw new IllegalArgumentException("SINGLE_BALL_FEEDER_POWER must be between zero and one");
        }
        if (TUNING_MODE) {
            requireFinite(TUNING_TARGET_X, "TUNING_TARGET_X");
            requireFinite(TUNING_TARGET_Y, "TUNING_TARGET_Y");
            validateShot(new Shot(0, TUNING_FLYWHEEL_RPM, TUNING_INTAKE_POWER,
                    TUNING_TRANSFER_POWER, TUNING_FEEDER_POWER), "Tuning override");
        }
    }

    /** Autonomous shares calibration rows, without inheriting TeleOp's enable/tuning switches. */
    public static void validateMapConfiguration() {
        validateDistanceBonus();
        shotSnapshot();
        aimSnapshot();
    }

    private static void validateDistanceBonus() {
        if (!Double.isFinite(ADDITIONAL_RPM_BONUS_START_INCHES) || ADDITIONAL_RPM_BONUS_START_INCHES < 0
                || !Double.isFinite(ADDITIONAL_RPM_BONUS) || ADDITIONAL_RPM_BONUS < 0
                || !Double.isFinite(DISTANCE_RPM_BONUS_START_INCHES) || DISTANCE_RPM_BONUS_START_INCHES < 0
                || !Double.isFinite(DISTANCE_RPM_BONUS) || DISTANCE_RPM_BONUS < 0)
            throw new IllegalArgumentException("Distance RPM bonus and start distance must be finite and nonnegative");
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

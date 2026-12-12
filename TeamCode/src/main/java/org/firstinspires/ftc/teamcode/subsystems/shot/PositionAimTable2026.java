package org.firstinspires.ftc.teamcode.subsystems.shot;

import com.bylazar.configurables.annotations.Configurable;
import java.util.function.DoubleUnaryOperator;

/** TeleOp-only local aim corrections from reviewed stationary shots and approved adjustments. */
@Configurable
public final class PositionAimTable2026 {
    private PositionAimTable2026() {}

    public static boolean ENABLED = true;
    // Experimental picture-derived rule, applied by TeleOp AFTER the preferred aim lookup.
    public static boolean ENFORCE_VISUAL_INTERIOR = true;
    public static boolean VISUAL_AIM_FOR_FAR_SIDE = true;
    // Blend the current table target toward the full continuous picture target in both axes.
    public static double VISUAL_TARGET_BLEND = 0.25;
    // Field-X correction for the corner tile; folded Y shares it across field halves.
    public static boolean NEAR_CORNER_AIM_ENABLED = true;
    public static double NEAR_CORNER_AIM_X_OFFSET = 1.5;
    public static boolean UPPER_RIGHT_AIM_ENABLED = true;
    public static double UPPER_RIGHT_AIM_X_OFFSET = 4.5;
    public static boolean UPPER_WALL_LEFT_AIM_ENABLED = true;
    public static double UPPER_WALL_LEFT_AIM_X_OFFSET = -1.25;
    public static final double UPPER_WALL_AIM_MIN_X = 78.271;
    public static final double UPPER_WALL_AIM_MAX_X = 92.1761;
    public static final double UPPER_WALL_AIM_MIN_Y = 134.7253;
    public static final double UPPER_WALL_AIM_MAX_Y = 135.8258;
    public static final double UPPER_WALL_AIM_FADE_INCHES = 6.0;
    // User-approved upper-corner picture experiment, independent of the mirrored lower anchor.
    public static boolean UPPER_CORNER_AIM_ENABLED = true;
    public static double UPPER_CORNER_TARGET_X = 69.55681732299973;
    public static final double UPPER_CORNER_ROBOT_X = 10.3387;
    public static final double UPPER_CORNER_ROBOT_Y = 133.0183;
    public static final double UPPER_CORNER_RADIUS_INCHES = 4.0;
    public static boolean LOWER_CORNER_AIM_ENABLED = true;
    public static double LOWER_CORNER_TARGET_X = 68.0;
    public static final double LOWER_CORNER_ROBOT_X = 10.338682640255906;
    public static final double LOWER_CORNER_ROBOT_Y = 10.98165076548659;
    public static final double LOWER_CORNER_RADIUS_INCHES = 4.0;
    // Lower close-wall only: deliberately not folded/mirrored to the upper side.
    public static boolean LOWER_WALL_RIGHT_AIM_ENABLED = true;
    public static double LOWER_WALL_RIGHT_AIM_X_OFFSET = 5.0;
    public static final double LOWER_WALL_RIGHT_MIN_X = 77.45;
    public static final double LOWER_WALL_RIGHT_MAX_Y = 24.0;
    public static final double LOWER_WALL_RIGHT_FADE_INCHES = 6.0;
    public static boolean LOWER_LOCAL_AIM_ENABLED = true;
    public static double LOWER_LOCAL_AIM_ROBOT_X = 14.96;
    public static double LOWER_LOCAL_AIM_ROBOT_Y = 5.4083;
    public static double LOWER_LOCAL_AIM_RADIUS_INCHES = 6.0;
    public static double LOWER_LOCAL_AIM_X_OFFSET = -1.0;
    public static boolean UPPER_LOCAL_AIM_ENABLED = true;
    public static double UPPER_LOCAL_AIM_ROBOT_X = 26.612;
    public static double UPPER_LOCAL_AIM_ROBOT_Y = 135.3118;
    public static double UPPER_LOCAL_AIM_RADIUS_INCHES = 6.0;
    public static double UPPER_LOCAL_AIM_X_OFFSET = -1.0;
    // Approved lower +0.5 X and upper +1 X patches; smooth six-inch fade.
    public static boolean LOWER_RIGHT_LOCAL_AIM_ENABLED = false; // Rollback both recent mirrored patches.
    public static boolean MIRROR_LOWER_RIGHT_LOCAL_AIM_TO_UPPER = true;
    public static double LOWER_RIGHT_LOCAL_AIM_X1 = 94.8;
    public static double LOWER_RIGHT_LOCAL_AIM_Y1 = 15.315;
    public static double LOWER_RIGHT_LOCAL_AIM_X2 = 86.937;
    public static double LOWER_RIGHT_LOCAL_AIM_Y2 = 10.965;
    public static double LOWER_RIGHT_LOCAL_AIM_RADIUS_INCHES = 6.0;
    public static double LOWER_RIGHT_LOCAL_AIM_X_OFFSET = 0.5;
    public static double UPPER_RIGHT_LOCAL_AIM_X_OFFSET = 1.0;

    public static double lowerRightLocalAimCorrection(double x,double y) {
        if(!ENABLED || !LOWER_RIGHT_LOCAL_AIM_ENABLED || !Double.isFinite(x) || !Double.isFinite(y)
                || x<0 || x>144 || y<0 || y>144)return 0;
        double offset=y>72?UPPER_RIGHT_LOCAL_AIM_X_OFFSET:LOWER_RIGHT_LOCAL_AIM_X_OFFSET;
        if(y>72) {
            if(!MIRROR_LOWER_RIGHT_LOCAL_AIM_TO_UPPER)return 0;
            y=FIELD_Y_SUM_INCHES-y;
        }
        double first=smoothUnit(1-Math.hypot(x-LOWER_RIGHT_LOCAL_AIM_X1,y-LOWER_RIGHT_LOCAL_AIM_Y1)
                /LOWER_RIGHT_LOCAL_AIM_RADIUS_INCHES);
        double second=smoothUnit(1-Math.hypot(x-LOWER_RIGHT_LOCAL_AIM_X2,y-LOWER_RIGHT_LOCAL_AIM_Y2)
                /LOWER_RIGHT_LOCAL_AIM_RADIUS_INCHES);
        return offset*(first+second);
    }

    public static boolean UPPER_CENTER_LOCAL_AIM_ENABLED = false; // Rollback the recent X61.8726 patch.
    public static double UPPER_CENTER_LOCAL_AIM_ROBOT_X = 61.8726;
    public static double UPPER_CENTER_LOCAL_AIM_ROBOT_Y = 133.7787;
    public static double UPPER_CENTER_LOCAL_AIM_RADIUS_INCHES = 6.0;
    public static double UPPER_CENTER_LOCAL_AIM_X_OFFSET = 0.5;

    public static double upperCenterLocalAimCorrection(double x,double y) {
        if(!ENABLED || !UPPER_CENTER_LOCAL_AIM_ENABLED || !Double.isFinite(x) || !Double.isFinite(y)
                || x<0 || x>144 || y<=72 || y>144)return 0;
        return UPPER_CENTER_LOCAL_AIM_X_OFFSET*smoothUnit(1-Math.hypot(
                x-UPPER_CENTER_LOCAL_AIM_ROBOT_X,y-UPPER_CENTER_LOCAL_AIM_ROBOT_Y)
                /UPPER_CENTER_LOCAL_AIM_RADIUS_INCHES);
    }

    public static double upperLocalAimCorrection(double x,double y) {
        if(!ENABLED || !UPPER_LOCAL_AIM_ENABLED || !Double.isFinite(x) || !Double.isFinite(y)
                || x<0 || x>144 || y<=72 || y>144)return 0;
        double t=Math.max(0,Math.min(1,1-Math.hypot(x-UPPER_LOCAL_AIM_ROBOT_X,y-UPPER_LOCAL_AIM_ROBOT_Y)/UPPER_LOCAL_AIM_RADIUS_INCHES));
        return UPPER_LOCAL_AIM_X_OFFSET*t*t*(3-2*t);
    }

    public static double lowerLocalAimCorrection(double x,double y) {
        if(!ENABLED || !LOWER_LOCAL_AIM_ENABLED || !Double.isFinite(x) || !Double.isFinite(y)
                || x<0 || x>144 || y<0 || y>=72)return 0;
        double t=Math.max(0,Math.min(1,1-Math.hypot(x-LOWER_LOCAL_AIM_ROBOT_X,y-LOWER_LOCAL_AIM_ROBOT_Y)/LOWER_LOCAL_AIM_RADIUS_INCHES));
        return LOWER_LOCAL_AIM_X_OFFSET*t*t*(3-2*t);
    }
    public static double VISUAL_CORNER_INSET_INCHES = 1.0;
    public static double VISUAL_SIDE_TRANSITION_INCHES = 18.0;
    public static double VISUAL_INTERIOR_MIN_X = 52.0;
    public static double VISUAL_INTERIOR_MAX_X = 63.0;
    public static double VISUAL_LOWER_SLICE_Y = 54.0;
    public static double VISUAL_UPPER_SLICE_Y = 92.0;

    public static boolean FIELD_AIM_TRIMS_ENABLED = true;
    /** Physical field positions: these adjustments do not mirror across field halves. */
    public static final class FieldAimTrim {
        public final double robotX, robotY, deltaX, radius, confidence;
        public FieldAimTrim(double x,double y,double dx,double radius) {
            this(x,y,dx,radius,1.0);
        }
        public FieldAimTrim(double x,double y,double dx,double radius,double confidence) {
            robotX=x;robotY=y;deltaX=dx;this.radius=radius;this.confidence=confidence;
        }
    }
    public static FieldAimTrim[] FIELD_AIM_TRIMS = {
            new FieldAimTrim(15.967867393193284, 10.787670706200789, 1.5, 2.0, 4.0), // log34 note2 seq2; final fieldX correction
            new FieldAimTrim(108.01429087721458, 7.101740198811208, 1.0, 2.0, 4.0), // log34 note4 seq4; final fieldX correction
            new FieldAimTrim(81.52116910679135, 10.597429650975023, 1.5, 2.0, 4.0), // log34 note7 seq7; final fieldX correction
            new FieldAimTrim(104.40780519500493, 10.599907101608638, 3.0, 2.0, 4.0), // log34 note9 seq9; final fieldX correction
            new FieldAimTrim(93.83378637118602, 14.537460447296382, 2.5, 2.0, 4.0), // log34 note10 seq10; final fieldX correction
            new FieldAimTrim(104.91047536294292, 15.837622214490034, 2.0, 2.0, 4.0), // log34 note16 seq18; final fieldX correction
            new FieldAimTrim(105.90469480499509, 15.926299808532235, 3.0, 2.0, 4.0), // log34 note21 seq24; final fieldX correction
            new FieldAimTrim(107.45690052903544, 126.53559647207186, 1.5, 2.0, 4.0), // log35 note10 seq10; final fieldX correction
            new FieldAimTrim(100.09973240649607, 126.92307840182087, 1.5, 2.0, 4.0), // log35 note11 seq11; final fieldX correction
            new FieldAimTrim(94.67837836798721, 120.89706300750493, 3.0, 2.0, 4.0), // log35 note15 seq15; final fieldX correction
            new FieldAimTrim(98.86035348486712, 117.46367687315454, 3.0, 2.0, 4.0), // log35 note16 seq16; final fieldX correction
            new FieldAimTrim(98.35861566498524, 119.39058078555611, 4.0, 2.0, 4.0), // log35 note18 seq18; final fieldX correction
            new FieldAimTrim(96.10818697711613, 116.53125192236713, 4.0, 2.0, 4.0), // log35 note19 seq19; final fieldX correction

            new FieldAimTrim(100.94709261195867, 131.49669737327756, -2.0, 3.0, 1.0), // log33 volley17; user confirms nearby13 also marginal
            new FieldAimTrim(61.824859859436515, 133.29257274237204, -2.0, 2.0, 1.0), // log32 volley 12
            new FieldAimTrim(59.56032580278051, 10.971290408156989, -2.0, 2.0, 1.0), // log32 volley 14
            new FieldAimTrim(41.48159237358514, 127.16193251722441, -2.0, 2.0, 1.0), // log32 volley 16
            new FieldAimTrim(34.34949980007382, 10.644363042876476, 0.0, 2.0, 4.0), // protected log34 note1; successful tested setting
            new FieldAimTrim(77.07767997201033, 10.12177474855438, 0.0, 2.0, 4.0), // protected log34 note5; successful tested setting
            new FieldAimTrim(42.35823503629429, 10.909595639686886, 0.0, 2.0, 4.0), // protected log34 note6; successful tested setting
            new FieldAimTrim(32.67977016178642, 9.557969701571729, 0.0, 2.0, 4.0), // protected log34 note8; successful tested setting
            new FieldAimTrim(37.22924900805856, 15.990581362266239, 0.0, 2.0, 4.0), // protected log34 note14; successful tested setting
            new FieldAimTrim(22.613835372324065, 17.992975430225766, 0.0, 2.0, 4.0), // protected log34 note17; successful tested setting
            new FieldAimTrim(62.63585849071112, 130.27021753506398, 0.0, 2.0, 4.0), // protected log35 note1; successful tested setting
            new FieldAimTrim(39.142809289646905, 130.41644239050197, 0.0, 2.0, 4.0), // protected log35 note2; successful tested setting
            new FieldAimTrim(38.550585649144935, 130.79218826894686, 0.0, 2.0, 4.0), // protected log35 note3; successful tested setting
            new FieldAimTrim(26.681934266578494, 126.7089170921506, 0.0, 2.0, 4.0), // protected log35 note6; successful tested setting
            new FieldAimTrim(76.78416815329724, 128.1537201648622, 0.0, 2.0, 4.0), // protected log35 note7; successful tested setting
            new FieldAimTrim(84.75368710014764, 126.16635780634843, 0.0, 2.0, 4.0), // protected log35 note9; successful tested setting
            new FieldAimTrim(47.083168330155026, 125.09175458292323, 0.0, 2.0, 4.0), // protected log35 note12; successful tested setting
            new FieldAimTrim(31.96845347487082, 131.2087171659695, 0.0, 2.0, 4.0), // protected log35 note13; successful tested setting
            new FieldAimTrim(63.44835176242618, 127.85974217212107, 0.0, 2.0, 4.0), // protected log35 note14; successful tested setting
            new FieldAimTrim(42.26789819912647, 127.30824387918308, -1.4114655651211068, 2.0, 4.0), // protected log35 note17; successful tested setting
    };

    // Corrections fade smoothly to the existing X map at this distance from measured positions.
    public static double INFLUENCE_RADIUS_INCHES = 4.0;
    public static final double FIELD_Y_SUM_INCHES = 144.0;

    /** Fold only Y: near y=10 and far y=134 share the same calibration. X is unchanged. */
    public static double foldedY(double robotY) {
        return Math.min(robotY, FIELD_Y_SUM_INCHES - robotY);
    }

    public static final class Point {
        public final double robotX, foldedY, targetX;
        public Point(double robotX, double foldedY, double targetX) {
            this.robotX = robotX;
            this.foldedY = foldedY;
            this.targetX = targetX;
        }
    }

    // GENERATED POINTS BEGIN: scripts/build_position_aim_2026.py
    public static final String DATA_REVISION = "66b95eaae213";
    public static Point[] POINTS = {
            new Point(6.5337251678226504, 14.570958895946111, 84.010381047541), // 20261207_173350_147 seq 58
            new Point(7.663895013764149, 11.906619094488178, 60.75706661216361), // 20261206_visual_goal_trial seq 2
            new Point(7.68290782537986, 22.134938638041334, 61.72560946906988), // 20261206_visual_goal_trial seq 3
            new Point(8.36406978096549, 14.091985266978327, 60.65441281016704), // 20261206_visual_goal_trial seq 4
            new Point(9.652890182855561, 4.923255800262211, 61.0), // 20261204_182355_304 seq 12
            new Point(10.110761987881398, 33.089054137703, 65.09686702291484), // 20261206_visual_goal_trial seq 6
            new Point(10.338682640255906, 10.98165076548659, 84.01581463387664), // 20261207_173350_147 seq 54
            new Point(10.62563918706939, 5.438829557163509, 61.0), // 20261204_182355_304 seq 4
            new Point(10.724156897837721, 15.193655659833293, 61.25700287921388), // 20261205_010234_278 seq 11
            new Point(11.326310766024852, 8.107903548113004, 63.47472284698276), // 20261206_155116_258 seq 9
            new Point(12.981953057717151, 22.765984482652556, 62.14993319087006), // 20261206_visual_goal_trial seq 10
            new Point(14.950973630890134, 9.478921965351255, 61.22118712079191), // 20261207_173350_147 seq 35
            new Point(14.965546375184548, 5.4082507035863685, 61.0), // 20261204_192202_832 seq 25
            new Point(19.542188268946852, 31.647973248339074, 62.645329446677714), // 20261206_visual_goal_trial seq 12
            new Point(19.722099003829356, 3.5279020174281803, 59.73388784819251), // 20261206_143018_306 seq 17
            new Point(20.11931652159203, 8.71631952721303, 61.6794028162741), // 20261207_173350_147 seq 32
            new Point(21.221671517439717, 21.535092811884837, 60.99999999999999), // 20261204_192202_832 seq 31
            new Point(23.112807386503444, 14.282356322281005, 58.5), // 20261205_010234_278 seq 10
            new Point(23.865039254736715, 24.79631174643208, 61.00000000000001), // 20261204_192202_832 seq 39
            new Point(24.49144258273868, 12.22396345964566, 59.0), // 20261205_010635_544 seq 2
            new Point(26.612594484344243, 8.688215721310593, 61.00000000000001), // 20261207_173350_147 seq 23
            new Point(30.014021265225146, 24.496134119709637, 59.873782847658866), // 20261205_010635_544 seq 15
            new Point(30.075777309147394, 14.418009119709637, 59.85971143842136), // 20261204_204636_694 seq 23
            new Point(31.065527247631646, 10.95920953224963, 60.45866391977651), // 20261205_002328_267 seq 20
            new Point(31.65464626522515, 16.964347779281496, 60.81517245155932), // 20261204_204636_694 seq 15
            new Point(32.156187042476624, 13.12194103331078, 60.29303889726964), // 20261205_010234_278 seq 9
            new Point(32.61036549966167, 6.873919869971088, 60.296603904460284), // 20261204_204636_694 seq 3
            new Point(33.01210658756767, 9.16688934085876, 60.247653301037644), // 20261207_173350_147 seq 16
            new Point(35.07079116941437, 26.644975316806097, 61.30490557836837), // 20261206_130746_133 seq 11
            new Point(35.15720157172736, 2.161872743621586, 58.076364851414084), // 20261204_192202_832 seq 33
            new Point(37.589808186208174, 12.261680302657481, 58.96784110813999), // 20261205_010635_544 seq 3
            new Point(37.833014060193165, 15.297711469995694, 59.694793683870586), // 20261204_195002_362 seq 1, 20261204_182355_304 seq 7
            new Point(38.52293480099656, 21.073031688299707, 59.863996011461154), // 20261205_002328_267 seq 26
            new Point(38.61632579893578, 8.923133189283957, 59.84519773705856), // 20261207_173350_147 seq 1
            new Point(39.812807098148376, 20.531117356668304, 61.430335819884), // 20261206_130746_133 seq 9
            new Point(40.02555066206324, 14.238065944881896, 60.22889326320646), // 20261207_183244_882 seq 6
            new Point(41.273073211429626, 14.048876184178141, 63.16630882723728), // 20261207_183244_882 seq 2
            new Point(43.84273018423967, 8.451324222594735, 60.896582609545554), // 20261207_173350_147 seq 5
            new Point(44.66154804379921, 12.012350728192668, 60.22399019670787), // 20261205_010234_278 seq 8
            new Point(44.80471152958908, 4.771930664543092, 61.353126048178446), // 20261206_130746_133 seq 3
            new Point(46.43507589505413, 14.992806502214563, 59.24119734466285), // 20261205_010635_544 seq 14
            new Point(49.07935915969488, 0.2183593352009931, 62.155269191735684), // 20261206_130746_133 seq 4
            new Point(49.21223317544292, 16.320590282049707, 60.91808233407637), // 20261204_202301_677 seq 4, 20261204_202301_677 seq 3
            new Point(49.29610605314961, 1.3956143536905603, 62.151647199865366), // 20261206_130746_133 seq 7
            new Point(49.49256716750738, 12.069827102300689, 60.86315007338064), // 20261205_002328_267 seq 24
            new Point(53.71965062899853, 10.464810348871186, 60.017851629853794), // 20261207_173350_147 seq 3
            new Point(54.27546463613435, 16.426700141486208, 60.26342527512834), // 20261205_002328_267 seq 13
            new Point(54.36564287801427, 19.44840558870571, 60.31352980278625), // 20261205_002328_267 seq 10
            new Point(55.22575318343996, 18.61803526390254, 60.79142136164409), // 20261206_130746_133 seq 2
            new Point(55.434080108882874, 11.441982960137778, 60.90717125851656), // 20261204_204636_694 seq 20
            new Point(55.597423643577756, 6.218675628421813, 59.49792763700926), // 20261206_143018_306 seq 13
            new Point(57.37810270054134, 12.008383443036418, 59.691695008637225), // 20261205_010234_278 seq 7
            new Point(58.2742141363189, 22.269821527436022, 60.86445295509058), // 20261206_130746_133 seq 10
            new Point(58.810338298166826, 15.243387057086608, 59.56824069893163), // 20261204_204636_694 seq 4
            new Point(59.38108429195374, 12.728152297613178, 59.5190441471932), // 20261205_010635_544 seq 4
            new Point(61.87255859375001, 10.221326933132381, 59.304286714416506), // 20261204_204636_694 seq 17
            new Point(62.16468150221457, 11.358869417445845, 59.2791066169008), // 20261205_002328_267 seq 14
            new Point(62.523678757074315, 14.188497708538392, 59.24816215611627), // 20261204_192202_832 seq 32
            new Point(63.894297682394196, 19.03703440268208, 59.13001901432081), // 20261204_182355_304 seq 19
            new Point(66.15697665477363, 15.350789708415334, 58.9349830362432), // 20261204_202301_677 seq 7
            new Point(66.7395980714813, 8.082901361420399, 59.71935297449873), // 20261206_130746_133 seq 6
            new Point(66.8810698742003, 13.744704839751478, 58.8165474579577), // 20261205_002328_267 seq 6, 20261204_195002_362 seq 4
            new Point(68.28840120570867, 23.169229822834637, 59.63395022018298), // 20261206_130746_133 seq 8
            new Point(72.79257947065699, 7.0165511003629435, 57.64065542893859), // 20261206_143018_306 seq 9
            new Point(73.27999084953248, 13.581616018700771, 57.56688774033297), // 20261205_010635_544 seq 5
            new Point(73.75002402958907, 9.727766983152375, 56.93939862492971), // 20261206_143018_306 seq 8
            new Point(75.70991095595473, 8.596011785071667, 52.71978662698163), // 20261206_143018_306 seq 12
            new Point(75.91820904589075, 10.95058050681287, 53.93074444964023), // 20261205_010234_278 seq 6
            new Point(76.55607929379921, 23.20670636995571, 54.045611967756265), // 20261205_010635_544 seq 12
            new Point(77.45888537309303, 12.557479978546384, 53.31195619513297), // 20261207_173350_147 seq 2
            new Point(79.10552738219735, 6.891287856214628, 54.97172110181829), // 20261204_204636_694 seq 25
            new Point(79.95331531434547, 12.607137124369464, 54.59318779526478), // 20261204_192202_832 seq 41
            new Point(81.9534806379183, 11.822495347871556, 53.7001234275434), // 20261204_195002_362 seq 10
            new Point(83.23491134042816, 7.566164031742119, 53.127970672654364), // 20261204_192202_832 seq 21
            new Point(84.11170298658956, 9.101079505259596, 51.33803986137252), // 20261206_143018_306 seq 14
            new Point(84.53003890871064, 24.762210395392472, 52.700976242283396), // 20261205_010234_278 seq 2
            new Point(87.85798320620079, 26.68900713582677, 51.742654367320924), // 20261205_010635_544 seq 11
            new Point(88.48495363250493, 14.472239096333652, 53.03387443146101), // 20261205_010635_544 seq 6
            new Point(89.21992264394686, 11.222179502952741, 51.87290972201511), // 20261204_195002_362 seq 6
            new Point(90.44344203678642, 14.52656302865096, 52.74900604973307), // 20261204_192202_832 seq 4
            new Point(90.86628590981792, 19.01015394315945, 53.05178176912824), // 20261204_195002_362 seq 3
            new Point(90.96152958907481, 15.419471320204847, 53.25942748441914), // 20261204_204636_694 seq 1
            new Point(92.99805648683564, 14.68209334245817, 53.50754098745025), // 20261204_185946_655 seq 2
            new Point(94.88945427842029, 15.315549354853593, 52.35410108967707), // 20261204_202301_677 seq 1
            new Point(95.26131697527066, 23.828276386411172, 53.49639305154201), // 20261205_010234_278 seq 1
            new Point(95.76569804995079, 13.294885590320497, 52.783800361093206), // 20261205_010234_278 seq 5
            new Point(95.93230960875985, 27.16024660125491, 53.21708245485129), // 20261206_visual_goal_trial seq 77
            new Point(95.99931371493602, 14.31843675027682, 51.677270355976816), // 20261204_192202_832 seq 10
            new Point(97.52571166031004, 13.110549566313978, 50.74642000926138), // 20261204_195002_362 seq 7
            new Point(99.70978023499016, 12.125215305118111, 50.43925585036093), // 20261204_192202_832 seq 3
            new Point(100.01955047367126, 15.851274625522883, 50.58097937339628), // 20261204_182355_304 seq 5
            new Point(101.8277386042077, 30.501109205831682, 50.055818272273854), // 20261206_visual_goal_trial seq 82
            new Point(102.74691844549704, 13.303214245893825, 51.828782258614204), // 20261204_192202_832 seq 16
            new Point(102.99789308562994, 18.560125396007628, 51.94360610464798), // 20261204_192202_832 seq 35
            new Point(103.2302688238189, 8.749718253068098, 52.27069390350531), // 20261204_204636_694 seq 18
            new Point(103.73439999077264, 15.086762195497045, 54.30664790146189), // 20261206_visual_goal_trial seq 86
            new Point(104.74586306594489, 12.667805829386072, 55.26985973310931), // 20261206_visual_goal_trial seq 87
            new Point(105.1068740003691, 19.061612106683686, 54.84972048775182), // 20261206_visual_goal_trial seq 88
            new Point(105.39619986466536, 14.57752714382383, 54.96023716961983), // 20261206_visual_goal_trial seq 89
            new Point(112.0902, 14.19380000000001, 54.9787414197962), // 20261206_visual_goal_trial seq 93
            new Point(112.11890994094489, 31.242489311638764, 50.53472053014798), // 20261206_visual_goal_trial seq 90
            new Point(113.59681617556595, 16.418212890624986, 54.58625220082784), // 20261206_visual_goal_trial seq 91
            new Point(114.45047213336615, 14.568165215920288, 55.001955628929124), // 20261206_visual_goal_trial seq 92
    };
    // GENERATED POINTS END

    public static final class Result {
        public final double targetX, nearestDistanceInches;
        public final int pointsUsed;
        private Result(double targetX, double nearest, int count) {
            this.targetX = targetX;
            nearestDistanceInches = nearest;
            pointsUsed = count;
        }
    }

    public static void validateConfiguration() {
        if (!ENABLED) return;
        if (!Double.isFinite(NEAR_CORNER_AIM_X_OFFSET))
            throw new IllegalArgumentException("NEAR_CORNER_AIM_X_OFFSET must be finite");
        if (!Double.isFinite(UPPER_RIGHT_AIM_X_OFFSET))
            throw new IllegalArgumentException("UPPER_RIGHT_AIM_X_OFFSET must be finite");
        validateLocalAimExperiments();
        validateVisualConstraint();
        snapshot();
    }

    public static final class ConstrainedTarget {
        public final double targetX, targetY;
        public final String reason;
        private ConstrainedTarget(double x, double y, String reason) {
            targetX=x; targetY=y; this.reason=reason;
        }
    }

    private static void validateVisualConstraint() {
        if (!ENFORCE_VISUAL_INTERIOR) return;
        if (!Double.isFinite(VISUAL_TARGET_BLEND) || VISUAL_TARGET_BLEND < 0 || VISUAL_TARGET_BLEND > 1)
            throw new IllegalArgumentException("VISUAL_TARGET_BLEND must be finite between zero and one");
        if (!Double.isFinite(VISUAL_INTERIOR_MIN_X) || !Double.isFinite(VISUAL_INTERIOR_MAX_X)
                || VISUAL_INTERIOR_MIN_X < 0 || VISUAL_INTERIOR_MAX_X > FIELD_Y_SUM_INCHES
                || VISUAL_INTERIOR_MIN_X >= VISUAL_INTERIOR_MAX_X
                || !Double.isFinite(VISUAL_LOWER_SLICE_Y) || !Double.isFinite(VISUAL_UPPER_SLICE_Y)
                || VISUAL_LOWER_SLICE_Y < 0 || VISUAL_LOWER_SLICE_Y >= FIELD_Y_SUM_INCHES/2
                || VISUAL_UPPER_SLICE_Y <= FIELD_Y_SUM_INCHES/2 || VISUAL_UPPER_SLICE_Y > FIELD_Y_SUM_INCHES)
            throw new IllegalArgumentException("Visual goal guide requires ordered finite X bounds and one Y slice in each field half");
        if (VISUAL_AIM_FOR_FAR_SIDE && (!Double.isFinite(VISUAL_CORNER_INSET_INCHES)
                || VISUAL_CORNER_INSET_INCHES < 0
                || VISUAL_CORNER_INSET_INCHES >= (VISUAL_INTERIOR_MAX_X-VISUAL_INTERIOR_MIN_X)/2
                || !Double.isFinite(VISUAL_SIDE_TRANSITION_INCHES) || VISUAL_SIDE_TRANSITION_INCHES <= 0))
            throw new IllegalArgumentException("Visual far-side aiming needs an interior corner inset and a positive transition width");
    }

    /** Constrain every computed bearing, including X-only fallback and unrecorded locations. */
    public static ConstrainedTarget constrainTarget(double robotX, double robotY,
                                                    double preferredX, double preferredY) {
        ConstrainedTarget base=pictureTarget(robotX,robotY,preferredX,preferredY);
        if (!ENABLED) return base;
        if (!Double.isFinite(NEAR_CORNER_AIM_X_OFFSET))
            throw new IllegalArgumentException("NEAR_CORNER_AIM_X_OFFSET must be finite");
        if (!Double.isFinite(UPPER_RIGHT_AIM_X_OFFSET))
            throw new IllegalArgumentException("UPPER_RIGHT_AIM_X_OFFSET must be finite");
        validateLocalAimExperiments();
        double wall=UPPER_WALL_LEFT_AIM_ENABLED?upperWallWeight(robotX,robotY)*UPPER_WALL_LEFT_AIM_X_OFFSET:0;
        double corner=NEAR_CORNER_AIM_ENABLED?nearCornerWeight(robotX,robotY)*NEAR_CORNER_AIM_X_OFFSET:0;
        double upper=UPPER_RIGHT_AIM_ENABLED?upperRightWeight(robotX,robotY)*UPPER_RIGHT_AIM_X_OFFSET:0;
        double finalX=base.targetX+corner+upper+wall;
        double cornerTrialWeight=UPPER_CORNER_AIM_ENABLED?upperCornerWeight(robotX,robotY):0;
        finalX+=cornerTrialWeight*(UPPER_CORNER_TARGET_X-finalX);
        double lowerCornerWeight=LOWER_CORNER_AIM_ENABLED?lowerCornerWeight(robotX,robotY):0;
        finalX+=lowerCornerWeight*(LOWER_CORNER_TARGET_X-finalX);
        double lower=LOWER_WALL_RIGHT_AIM_ENABLED?lowerWallWeight(robotX,robotY)*LOWER_WALL_RIGHT_AIM_X_OFFSET:0;
        finalX+=lower;
        double fieldTrim=fieldAimTrimX(robotX,robotY);
        finalX+=fieldTrim;
        double localTrim=lowerLocalAimCorrection(robotX,robotY);
        finalX+=localTrim;
        double upperLocalTrim=upperLocalAimCorrection(robotX,robotY);
        finalX+=upperLocalTrim;
        double upperCenterLocalTrim=upperCenterLocalAimCorrection(robotX,robotY);
        finalX+=upperCenterLocalTrim;
        double lowerRightLocalTrim=lowerRightLocalAimCorrection(robotX,robotY);
        finalX+=lowerRightLocalTrim;
        return new ConstrainedTarget(finalX,base.targetY,
                base.reason+(corner==0?"":" + CORNER_X")+(upper==0?"":" + UPPER_RIGHT_X")+(wall==0?"":" + UPPER_WALL_LEFT_X")
                        +(cornerTrialWeight==0?"":" + UPPER_CORNER_TRIAL")+(lowerCornerWeight==0?"":" + LOWER_CORNER_TRIAL")+(lower==0?"":" + LOWER_WALL_RIGHT_X")+(fieldTrim==0?"":" + FIELD_AIM_TRIM")+(localTrim==0?"":" + LOWER_LOCAL_AIM")+(upperLocalTrim==0?"":" + UPPER_LOCAL_AIM")+(lowerRightLocalTrim==0?"":" + LOWER_RIGHT_LOCAL_AIM")+(upperCenterLocalTrim==0?"":" + UPPER_CENTER_LOCAL_AIM"));
    }

    /** Full correction in X0..24 / folded Y0..24; smooth fade to zero at30 inches. */
    public static double nearCornerWeight(double robotX,double robotY) {
        if (!Double.isFinite(robotX)||!Double.isFinite(robotY)||robotX<0||robotY<0||robotY>FIELD_Y_SUM_INCHES) return 0;
        return cornerAxisWeight(robotX)*cornerAxisWeight(foldedY(robotY));
    }
    private static double cornerAxisWeight(double position) {
        double t=Math.max(0,Math.min(1,(30-position)/6));
        return t*t*(3-2*t);
    }

    /** Upper field only: full correction in X72..120/Y120..144, six-inch smooth outer fade. */
    public static double upperRightWeight(double robotX,double robotY) {
        if (!Double.isFinite(robotX)||!Double.isFinite(robotY)||robotX<0||robotY<0||robotY>FIELD_Y_SUM_INCHES) return 0;
        return smoothUnit((robotX-66)/6)*smoothUnit((126-robotX)/6)*smoothUnit((robotY-114)/6);
    }
    private static double smoothUnit(double value) {
        double t=Math.max(0,Math.min(1,value));return t*t*(3-2*t);
    }

    private static void validateLocalAimExperiments() {
        if(!Double.isFinite(UPPER_CENTER_LOCAL_AIM_ROBOT_X) || !Double.isFinite(UPPER_CENTER_LOCAL_AIM_ROBOT_Y)
                || !Double.isFinite(UPPER_CENTER_LOCAL_AIM_RADIUS_INCHES) || !Double.isFinite(UPPER_CENTER_LOCAL_AIM_X_OFFSET)
                || UPPER_CENTER_LOCAL_AIM_ROBOT_X<0 || UPPER_CENTER_LOCAL_AIM_ROBOT_X>144
                || UPPER_CENTER_LOCAL_AIM_ROBOT_Y<=72 || UPPER_CENTER_LOCAL_AIM_ROBOT_Y>144
                || UPPER_CENTER_LOCAL_AIM_RADIUS_INCHES<=0)
            throw new IllegalArgumentException("Upper-center aim needs an upper-field center, finite offset and positive radius");
        double[] lowerRight={LOWER_RIGHT_LOCAL_AIM_X1,LOWER_RIGHT_LOCAL_AIM_Y1,
                LOWER_RIGHT_LOCAL_AIM_X2,LOWER_RIGHT_LOCAL_AIM_Y2,
                LOWER_RIGHT_LOCAL_AIM_RADIUS_INCHES,LOWER_RIGHT_LOCAL_AIM_X_OFFSET,UPPER_RIGHT_LOCAL_AIM_X_OFFSET};
        for(double v:lowerRight)if(!Double.isFinite(v))throw new IllegalArgumentException("Lower-right local aim settings must be finite");
        if(LOWER_RIGHT_LOCAL_AIM_X1<0 || LOWER_RIGHT_LOCAL_AIM_X1>144
                || LOWER_RIGHT_LOCAL_AIM_X2<0 || LOWER_RIGHT_LOCAL_AIM_X2>144
                || LOWER_RIGHT_LOCAL_AIM_Y1<0 || LOWER_RIGHT_LOCAL_AIM_Y1>=72
                || LOWER_RIGHT_LOCAL_AIM_Y2<0 || LOWER_RIGHT_LOCAL_AIM_Y2>=72
                || LOWER_RIGHT_LOCAL_AIM_RADIUS_INCHES<=0)
            throw new IllegalArgumentException("Lower-right aim needs lower-field centers and positive radius");
        if(!Double.isFinite(UPPER_LOCAL_AIM_ROBOT_X) || !Double.isFinite(UPPER_LOCAL_AIM_ROBOT_Y)
                || !Double.isFinite(UPPER_LOCAL_AIM_RADIUS_INCHES) || !Double.isFinite(UPPER_LOCAL_AIM_X_OFFSET)
                || UPPER_LOCAL_AIM_ROBOT_X<0 || UPPER_LOCAL_AIM_ROBOT_X>144 || UPPER_LOCAL_AIM_ROBOT_Y<=72
                || UPPER_LOCAL_AIM_ROBOT_Y>144 || UPPER_LOCAL_AIM_RADIUS_INCHES<=0)
            throw new IllegalArgumentException("Upper local aim needs an upper-field center, finite offset and positive radius");
        if(!Double.isFinite(LOWER_LOCAL_AIM_ROBOT_X) || !Double.isFinite(LOWER_LOCAL_AIM_ROBOT_Y)
                || !Double.isFinite(LOWER_LOCAL_AIM_RADIUS_INCHES) || !Double.isFinite(LOWER_LOCAL_AIM_X_OFFSET)
                || LOWER_LOCAL_AIM_ROBOT_X<0 || LOWER_LOCAL_AIM_ROBOT_X>144 || LOWER_LOCAL_AIM_ROBOT_Y<0
                || LOWER_LOCAL_AIM_ROBOT_Y>=72 || LOWER_LOCAL_AIM_RADIUS_INCHES<=0)
            throw new IllegalArgumentException("Lower local aim needs a lower-field center, finite offset and positive radius");
        validateFieldAimTrims();
        if(!Double.isFinite(LOWER_WALL_RIGHT_AIM_X_OFFSET))throw new IllegalArgumentException("Lower-wall aim offset must be finite");
        if(!Double.isFinite(LOWER_CORNER_TARGET_X)||LOWER_CORNER_TARGET_X<0||LOWER_CORNER_TARGET_X>FIELD_Y_SUM_INCHES)
            throw new IllegalArgumentException("Lower-corner target X must be finite field inches");
        if(!Double.isFinite(UPPER_CORNER_TARGET_X)||UPPER_CORNER_TARGET_X<0||UPPER_CORNER_TARGET_X>FIELD_Y_SUM_INCHES)
            throw new IllegalArgumentException("Upper-corner target X must be finite field inches");
        if(!Double.isFinite(UPPER_WALL_LEFT_AIM_X_OFFSET)) throw new IllegalArgumentException("Upper-wall aim offset must be finite");
    }
    private static FieldAimTrim[] validateFieldAimTrims() {
        if(!FIELD_AIM_TRIMS_ENABLED)return new FieldAimTrim[0];
        if(FIELD_AIM_TRIMS==null)throw new IllegalArgumentException("FIELD_AIM_TRIMS must be an array");
        FieldAimTrim[] points=FIELD_AIM_TRIMS.clone();
        for(FieldAimTrim p:points)if(p==null || !Double.isFinite(p.robotX)||!Double.isFinite(p.robotY)
                ||p.robotX<0||p.robotX>FIELD_Y_SUM_INCHES||p.robotY<0||p.robotY>FIELD_Y_SUM_INCHES
                ||!Double.isFinite(p.confidence)||p.confidence<=0||!Double.isFinite(p.deltaX)||!Double.isFinite(p.radius)||p.radius<=0)
            throw new IllegalArgumentException("Field aim trims require finite field positions, offset and positive radius");
        return points;
    }
    public static double fieldAimTrimX(double x,double y) {
        if(!Double.isFinite(x)||!Double.isFinite(y))return 0;
        FieldAimTrim[] points=validateFieldAimTrims();
        double nearest=Double.POSITIVE_INFINITY;
        for(FieldAimTrim p:points) {
            double d=Math.hypot(x-p.robotX,y-p.robotY);
            if(d>=p.radius)continue;
            if(d==0)return p.deltaX;
            nearest=Math.min(nearest,d);
        }
        if(!Double.isFinite(nearest))return 0;
        double sum=0,weighted=0,coverage=0;
        for(FieldAimTrim p:points) {
            double d=Math.hypot(x-p.robotX,y-p.robotY),ratio=d/p.radius;
            if(ratio>=1)continue;
            double weight=1-ratio*ratio;weight*=weight;
            coverage=Math.max(coverage,weight);
            // Cardinal weighting preserves each measured correction when supports overlap.
            double relative=nearest/d;weight*=relative*relative*p.confidence;
            sum+=weight;weighted+=weight*p.deltaX;
        }
        return sum==0?0:coverage*weighted/sum;
    }

    public static double lowerWallWeight(double x,double y) {
        if(!Double.isFinite(x)||!Double.isFinite(y)||x<0||x>FIELD_Y_SUM_INCHES||y<0||y>FIELD_Y_SUM_INCHES)return 0;
        double fade=LOWER_WALL_RIGHT_FADE_INCHES;
        return smoothUnit((x-LOWER_WALL_RIGHT_MIN_X+fade)/fade)*smoothUnit((LOWER_WALL_RIGHT_MAX_Y+fade-y)/fade);
    }

    public static double lowerCornerWeight(double x,double y) {
        double distance=Math.hypot(x-LOWER_CORNER_ROBOT_X,y-LOWER_CORNER_ROBOT_Y);
        if(!Double.isFinite(distance)||distance>=LOWER_CORNER_RADIUS_INCHES)return 0;
        double weight=1-distance*distance/(LOWER_CORNER_RADIUS_INCHES*LOWER_CORNER_RADIUS_INCHES);
        return weight*weight;
    }
    public static double upperCornerWeight(double x,double y) {
        double distance=Math.hypot(x-UPPER_CORNER_ROBOT_X,y-UPPER_CORNER_ROBOT_Y);
        if(!Double.isFinite(distance)||distance>=UPPER_CORNER_RADIUS_INCHES)return 0;
        double weight=1-distance*distance/(UPPER_CORNER_RADIUS_INCHES*UPPER_CORNER_RADIUS_INCHES);
        return weight*weight;
    }
    public static double upperWallWeight(double x,double y) {
        if(!Double.isFinite(x)||!Double.isFinite(y)||x<0||x>FIELD_Y_SUM_INCHES||y<0||y>FIELD_Y_SUM_INCHES)return 0;
        double fade=UPPER_WALL_AIM_FADE_INCHES;
        return smoothUnit((x-UPPER_WALL_AIM_MIN_X+fade)/fade)*smoothUnit((UPPER_WALL_AIM_MAX_X+fade-x)/fade)
                *smoothUnit((y-UPPER_WALL_AIM_MIN_Y+fade)/fade)*smoothUnit((UPPER_WALL_AIM_MAX_Y+fade-y)/fade);
    }

    private static ConstrainedTarget pictureTarget(double robotX,double robotY,double preferredX,double preferredY) {
        if (!ENABLED || !ENFORCE_VISUAL_INTERIOR)
            return new ConstrainedTarget(preferredX, preferredY, "DISABLED");
        validateVisualConstraint();
        if (!Double.isFinite(robotX) || !Double.isFinite(robotY)
                || !Double.isFinite(preferredX) || !Double.isFinite(preferredY)
                || robotY < 0 || robotY > FIELD_Y_SUM_INCHES)
            return new ConstrainedTarget(Double.NaN, Double.NaN, "INVALID_INPUT");
        ConstrainedTarget full=fullVisualTarget(robotX,robotY,preferredX,preferredY);
        double blend=VISUAL_TARGET_BLEND;
        return new ConstrainedTarget(preferredX+blend*(full.targetX-preferredX),
                preferredY+blend*(full.targetY-preferredY),blend==1?full.reason:"BLENDED_"+full.reason);
    }

    private static ConstrainedTarget fullVisualTarget(double robotX,double robotY,double preferredX,double preferredY) {
        double plane=robotY > FIELD_Y_SUM_INCHES/2 ? VISUAL_UPPER_SLICE_Y : VISUAL_LOWER_SLICE_Y;
        if (VISUAL_AIM_FOR_FAR_SIDE) {
            double center=(VISUAL_INTERIOR_MIN_X+VISUAL_INTERIOR_MAX_X)/2;
            double offset=(VISUAL_INTERIOR_MAX_X-VISUAL_INTERIOR_MIN_X)/2-VISUAL_CORNER_INSET_INCHES;
            double target=center+offset*Math.tanh((center-robotX)/VISUAL_SIDE_TRANSITION_INCHES);
            return new ConstrainedTarget(target,plane,"FAR_SIDE");
        }
        double denominator=preferredY-robotY;
        double fraction=(plane-robotY)/denominator;
        if (Double.isFinite(fraction) && fraction > 1e-9) {
            double crossing=robotX+(preferredX-robotX)*fraction;
            if (Double.isFinite(crossing)) {
                if (crossing >= VISUAL_INTERIOR_MIN_X && crossing <= VISUAL_INTERIOR_MAX_X)
                    return new ConstrainedTarget(preferredX, preferredY, "INSIDE");
                double limited=Math.max(VISUAL_INTERIOR_MIN_X,Math.min(VISUAL_INTERIOR_MAX_X,crossing));
                double target=robotX+(limited-robotX)/fraction;
                if (Double.isFinite(target) && target >= 0 && target <= FIELD_Y_SUM_INCHES)
                    return new ConstrainedTarget(target, preferredY, "CLAMP_X");
            }
        }
        // Wrong-facing/degenerate reference or an impractical off-field X: aim directly at the guide.
        return new ConstrainedTarget(Math.max(VISUAL_INTERIOR_MIN_X,
                Math.min(VISUAL_INTERIOR_MAX_X,preferredX)),plane,"DIRECT_SLICE");
    }

    private static Point[] snapshot() {
        if (!Double.isFinite(INFLUENCE_RADIUS_INCHES) || INFLUENCE_RADIUS_INCHES <= 0)
            throw new IllegalArgumentException("PositionAimTable2026 influence radius must be finite > 0");
        if (POINTS == null) throw new IllegalArgumentException("PositionAimTable2026.POINTS must be an array");
        Point[] rows = POINTS.clone();
        Point previous = null;
        for (Point p : rows) {
            if (p == null || !Double.isFinite(p.robotX) || !Double.isFinite(p.foldedY)
                    || !Double.isFinite(p.targetX) || p.foldedY < 0 || p.foldedY > 72)
                throw new IllegalArgumentException("Position aim rows require finite X/target and folded Y in [0,72]");
            if (previous != null && (p.robotX < previous.robotX
                    || (p.robotX == previous.robotX && p.foldedY <= previous.foldedY)))
                throw new IllegalArgumentException("Position aim points must be sorted by X then Y, without duplicates");
            previous = p;
        }
        return rows;
    }

    /**
     * Blend residuals relative to the unchanged X map, using every point inside a compact radius.
     * No nearest-k switching, snap radius, or extrapolated Y correction. At a measured position
     * the measured target is exact; at the radius boundary the correction tends to zero.
     */
    public static Result lookup(double robotX, double robotY, DoubleUnaryOperator baseline) {
        if (!ENABLED) return null;
        Point[] rows = snapshot();
        if (!Double.isFinite(robotX) || !Double.isFinite(robotY)
                || robotY < 0 || robotY > FIELD_Y_SUM_INCHES) return null;
        double base = baseline.applyAsDouble(robotX);
        if (!Double.isFinite(base)) return null;
        double y = foldedY(robotY), radius = INFLUENCE_RADIUS_INCHES;
        double nearest = Double.POSITIVE_INFINITY;
        for (Point p : rows) {
            double distance = Math.hypot(robotX - p.robotX, y - p.foldedY);
            if (distance == 0) return new Result(p.targetX, 0, 1);
            nearest = Math.min(nearest, distance);
        }
        if (nearest >= radius) return null;
        double weightSum = 0, correction = 0;
        int count = 0;
        for (Point p : rows) {
            double distance = Math.hypot(robotX - p.robotX, y - p.foldedY);
            if (distance >= radius) continue;
            double ratio = nearest / distance;
            double taper = 1 - (distance / radius) * (distance / radius);
            double weight = ratio * ratio * taper * taper;
            double pointBaseline = baseline.applyAsDouble(p.robotX);
            if (!Double.isFinite(pointBaseline)) return null;
            correction += weight * (p.targetX - pointBaseline);
            weightSum += weight;
            count++;
        }
        // The same compact taper controls coverage, preserving the old map in unmeasured areas.
        double coverage = 1 - (nearest / radius) * (nearest / radius);
        return new Result(base + coverage * coverage * (correction / weightSum), nearest, count);
    }
}

package org.firstinspires.ftc.teamcode.subsystems.shot;

import com.bylazar.configurables.annotations.Configurable;
import java.util.function.DoubleUnaryOperator;

/** TeleOp-only local aim corrections from reviewed stationary shots and approved adjustments. */
@Configurable
public final class PositionAimTable2026 {
    private PositionAimTable2026() {}

    public static boolean ENABLED = true;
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
    public static final String DATA_REVISION = "8ba3d32a99e4";
    public static Point[] POINTS = {
            new Point(6.957075464443898, 15.13340386818713, 59.63966663041115), // 20261205_010234_278 seq 12
            new Point(7.663895013764149, 11.906619094488178, 60.6675647414701), // 20261205_010635_544 seq 1
            new Point(7.68290782537986, 22.134938638041334, 59.57993117817015), // 20261205_010635_544 seq 17
            new Point(8.36406978096549, 14.091985266978327, 60.10002256876763), // 20261204_192202_832 seq 12
            new Point(9.652890182855561, 4.923255800262211, 61.0), // 20261204_182355_304 seq 12
            new Point(10.110761987881398, 33.089054137703, 60.47310248476798), // 20261205_010234_278 seq 13
            new Point(10.62563918706939, 5.438829557163509, 61.0), // 20261204_182355_304 seq 4
            new Point(10.724156897837721, 15.193655659833293, 61.25700287921388), // 20261205_010234_278 seq 11
            new Point(12.981953057717151, 22.765984482652556, 61.622428814087584), // 20261205_010635_544 seq 16
            new Point(14.965546375184548, 5.4082507035863685, 61.0), // 20261204_192202_832 seq 25
            new Point(19.542188268946852, 31.647973248339074, 60.53210187017177), // 20261205_010234_278 seq 14
            new Point(21.221671517439717, 21.535092811884837, 60.99999999999999), // 20261204_192202_832 seq 31
            new Point(23.112807386503444, 14.282356322281005, 58.5), // 20261205_010234_278 seq 10
            new Point(23.865039254736715, 24.79631174643208, 61.00000000000001), // 20261204_192202_832 seq 39
            new Point(24.49144258273868, 12.22396345964566, 59.0), // 20261205_010635_544 seq 2
            new Point(30.014021265225146, 24.496134119709637, 59.873782847658866), // 20261205_010635_544 seq 15
            new Point(30.075777309147394, 14.418009119709637, 59.85971143842136), // 20261204_204636_694 seq 23
            new Point(31.065527247631646, 10.95920953224963, 60.45866391977651), // 20261205_002328_267 seq 20
            new Point(31.65464626522515, 16.964347779281496, 60.81517245155932), // 20261204_204636_694 seq 15
            new Point(32.156187042476624, 13.12194103331078, 60.29303889726964), // 20261205_010234_278 seq 9
            new Point(32.61036549966167, 6.873919869971088, 60.296603904460284), // 20261204_204636_694 seq 3
            new Point(35.15720157172736, 2.161872743621586, 58.076364851414084), // 20261204_192202_832 seq 33
            new Point(37.589808186208174, 12.261680302657481, 58.96784110813999), // 20261205_010635_544 seq 3
            new Point(37.833014060193165, 15.297711469995694, 59.694793683870586), // 20261204_195002_362 seq 1, 20261204_182355_304 seq 7
            new Point(38.52293480099656, 21.073031688299707, 59.863996011461154), // 20261205_002328_267 seq 26
            new Point(39.59482988973302, 14.623423658956682, 60.12687714145287), // 20261204_212526_024 seq 8
            new Point(44.66154804379921, 12.012350728192668, 60.22399019670787), // 20261205_010234_278 seq 8
            new Point(46.43507589505413, 14.992806502214563, 59.24119734466285), // 20261205_010635_544 seq 14
            new Point(49.21223317544292, 16.320590282049707, 60.91808233407637), // 20261204_202301_677 seq 4, 20261204_202301_677 seq 3
            new Point(49.49256716750738, 12.069827102300689, 60.86315007338064), // 20261205_002328_267 seq 24
            new Point(54.27546463613435, 16.426700141486208, 60.26342527512834), // 20261205_002328_267 seq 13
            new Point(54.36564287801427, 19.44840558870571, 60.31352980278625), // 20261205_002328_267 seq 10
            new Point(55.434080108882874, 11.441982960137778, 60.90717125851656), // 20261204_204636_694 seq 20
            new Point(57.37810270054134, 12.008383443036418, 59.691695008637225), // 20261205_010234_278 seq 7
            new Point(58.810338298166826, 15.243387057086608, 59.56824069893163), // 20261204_204636_694 seq 4
            new Point(59.38108429195374, 12.728152297613178, 59.5190441471932), // 20261205_010635_544 seq 4
            new Point(61.87255859375001, 10.221326933132381, 59.304286714416506), // 20261204_204636_694 seq 17
            new Point(62.16468150221457, 11.358869417445845, 59.2791066169008), // 20261205_002328_267 seq 14
            new Point(62.523678757074315, 14.188497708538392, 59.24816215611627), // 20261204_192202_832 seq 32
            new Point(63.894297682394196, 19.03703440268208, 59.13001901432081), // 20261204_182355_304 seq 19
            new Point(66.15697665477363, 15.350789708415334, 58.9349830362432), // 20261204_202301_677 seq 7
            new Point(66.8810698742003, 13.744704839751478, 58.8165474579577), // 20261205_002328_267 seq 6, 20261204_195002_362 seq 4
            new Point(73.27999084953248, 13.581616018700771, 57.56688774033297), // 20261205_010635_544 seq 5
            new Point(75.91820904589075, 10.95058050681287, 53.93074444964023), // 20261205_010234_278 seq 6
            new Point(76.55607929379921, 23.20670636995571, 54.045611967756265), // 20261205_010635_544 seq 12
            new Point(79.10552738219735, 6.891287856214628, 54.97172110181829), // 20261204_204636_694 seq 25
            new Point(79.95331531434547, 12.607137124369464, 54.59318779526478), // 20261204_192202_832 seq 41
            new Point(81.9534806379183, 11.822495347871556, 53.7001234275434), // 20261204_195002_362 seq 10
            new Point(83.23491134042816, 7.566164031742119, 53.127970672654364), // 20261204_192202_832 seq 21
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
            new Point(95.99931371493602, 14.31843675027682, 51.677270355976816), // 20261204_192202_832 seq 10
            new Point(97.52571166031004, 13.110549566313978, 50.74642000926138), // 20261204_195002_362 seq 7
            new Point(99.70978023499016, 12.125215305118111, 50.43925585036093), // 20261204_192202_832 seq 3
            new Point(100.01955047367126, 15.851274625522883, 50.58097937339628), // 20261204_182355_304 seq 5
            new Point(101.8277386042077, 30.501109205831682, 51.55991258853408), // 20261205_010635_544 seq 10
            new Point(102.74691844549704, 13.303214245893825, 51.828782258614204), // 20261204_192202_832 seq 16
            new Point(102.99789308562994, 18.560125396007628, 51.94360610464798), // 20261204_192202_832 seq 35
            new Point(103.2302688238189, 8.749718253068098, 52.27069390350531), // 20261204_204636_694 seq 18
            new Point(103.73439999077264, 15.086762195497045, 54.441434955930525), // 20261205_010635_544 seq 7
            new Point(104.74586306594489, 12.667805829386072, 56.03064939194023), // 20261204_212526_024 seq 2
            new Point(105.1068740003691, 19.061612106683686, 56.926261823384465), // 20261204_192202_832 seq 34
            new Point(112.11890994094489, 31.242489311638764, 57.0), // 20261205_010635_544 seq 9
            new Point(113.59681617556595, 16.418212890624986, 57.54839533597806), // 20261205_010635_544 seq 8
            new Point(114.45047213336615, 14.568165215920288, 58.0), // 20261204_182355_304 seq 9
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
        snapshot();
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

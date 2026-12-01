import org.firstinspires.ftc.teamcode.util.HiveVisionTracker2026;
import org.firstinspires.ftc.teamcode.util.HiveVisionTracker2026.State;

/** Deterministic production-tracker checks. No camera, FTC runtime, or sleeps. */
public final class HiveVision2026Test {
    private static int checks;
    public static void main(String[] args) {
        distinctFramesAndFrozenCamera();
        pipelineAndTransportRecovery();
        clearViewAndDebounce();
        resetsRebootsAndLongGaps();
        liveTuningAndInvalidSettings();
        System.out.println("Passed " + checks + " hive vision checks.");
    }
    private static HiveVisionTracker2026 tracker() { return new HiveVisionTracker2026(0, 2, 250, .25); }
    private static boolean frame(HiveVisionTracker2026 t, long ms, double ts, boolean tag, boolean clear) {
        return t.update(ms * 1_000_000L, true, 0, ts, tag, clear);
    }
    private static void state(String name, HiveVisionTracker2026 t, State expected) {
        check(name + ": " + t.getState() + " / " + t.getReason(), t.getState() == expected);
    }
    private static void distinctFramesAndFrozenCamera() {
        HiveVisionTracker2026 t = tracker();
        check("initial frame age unavailable", Double.isNaN(t.getFrameAgeMs()));
        check("first image accepted", frame(t, 0, 100, true, false));
        state("one image cannot confirm UP", t, State.UNKNOWN);
        for (int ms = 10; ms <= 250; ms += 10) {
            check("HTTP duplicate is not a camera frame", !frame(t, ms, 100, true, false));
            state("repeated HTTP response cannot confirm UP", t, State.UNKNOWN);
            check("fresh confirming image remains usable", t.isFrameUsable());
        }
        frame(t, 251, 100, true, false);
        check("frozen camera reason", t.getReason().equals("CAMERA_FRAME_FROZEN"));
        check("frozen image unusable", !t.isFrameUsable());
        check("receipt refresh did not reset camera age", t.getFrameAgeMs() == 251);
        frame(t, 252, 101, true, false);
        state("recovery needs two new images", t, State.UNKNOWN);
        frame(t, 262, 102, true, false);
        state("two advancing images confirm UP", t, State.UP);
        frame(t, 513, 102, true, false);
        state("UP expires when camera freezes despite fresh HTTP", t, State.UNKNOWN);
        check("confirmed UP also reports freeze", t.getReason().equals("CAMERA_FRAME_FROZEN"));
    }
    private static void pipelineAndTransportRecovery() {
        HiveVisionTracker2026 t = tracker();
        frame(t, 0, 100, true, true); frame(t, 10, 101, true, true);
        state("setup UP", t, State.UP);
        check("wrong pipeline cannot be accepted", !t.update(20_000_000L, true, 1, 102, false, true));
        state("wrong pipeline immediately invalidates UP", t, State.UNKNOWN);
        check("wrong pipeline reason", t.getReason().equals("WRONG_PIPELINE"));
        t.update(400_000_000L, true, 1, 200, false, true);
        state("wrong pipeline never infers DOWN", t, State.UNKNOWN);
        frame(t, 410, 201, true, true);
        state("correct pipeline recovery begins new confirmation", t, State.UNKNOWN);
        frame(t, 420, 202, true, true);
        state("correct pipeline recovers UP", t, State.UP);
        t.update(430_000_000L, false, 0, 202, true, true);
        state("stale transport invalidates UP", t, State.UNKNOWN);
        check("stale transport reason", t.getReason().equals("TRANSPORT_STALE"));
        frame(t, 440, 202, true, true);
        state("replayed image cannot recover after transport failure", t, State.UNKNOWN);
        frame(t, 450, 203, true, true); frame(t, 460, 204, true, true);
        state("new images recover after transport failure", t, State.UP);
        for (double bad : new double[]{Double.NaN, Double.POSITIVE_INFINITY, -1}) {
            frame(t, 470, bad, true, true);
            state("invalid image timestamp UNKNOWN", t, State.UNKNOWN);
            check("invalid image timestamp reason", t.getReason().equals("INVALID_CAMERA_TIMESTAMP"));
        }
    }
    private static void clearViewAndDebounce() {
        HiveVisionTracker2026 t = tracker();
        for (int ms = 0; ms <= 500; ms += 100) frame(t, ms, ms, false, false);
        state("absence with unconfirmed view is UNKNOWN", t, State.UNKNOWN);
        check("unconfirmed view reason", t.getReason().equals("NO_TAG_VIEW_UNCONFIRMED"));
        frame(t, 510, 510, false, true);
        state("clear-view assertion starts a fresh absence window", t, State.UNKNOWN);
        frame(t, 610, 610, false, true); frame(t, 759, 759, false, true);
        state("absence less than debounce not DOWN", t, State.UNKNOWN);
        frame(t, 760, 760, false, true);
        state("fresh missing images with confirmed view infer DOWN", t, State.DOWN);
        frame(t, 770, 760, false, false);
        state("removing view assertion invalidates DOWN even on duplicate", t, State.UNKNOWN);
        frame(t, 780, 780, true, false); frame(t, 790, 790, true, false);
        state("positive tag observation needs no clear-view assumption", t, State.UP);
        frame(t, 800, 800, false, false);
        state("brief loss keeps prior UP during debounce", t, State.UP);
        frame(t, 900, 900, false, false); frame(t, 1050, 1050, false, false);
        state("UP expires to UNKNOWN after unconfirmed-view loss", t, State.UNKNOWN);
        frame(t, 1060, 1060, true, false);
        frame(t, 1070, 1070, false, false);
        frame(t, 1080, 1080, true, false);
        state("miss resets consecutive positive frame count", t, State.UNKNOWN);
        frame(t, 1090, 1090, true, false);
        state("consecutive positives recover", t, State.UP);
        // A duplicate image must not finish an absence debounce.
        frame(t, 1100, 1100, false, true);
        frame(t, 1350, 1100, false, true);
        state("duplicate missing image cannot infer DOWN", t, State.UP);
        frame(t, 1351, 1100, false, true);
        state("missing-image freeze becomes UNKNOWN", t, State.UNKNOWN);
    }
    private static void resetsRebootsAndLongGaps() {
        HiveVisionTracker2026 t = tracker();
        frame(t, 0, 0, true, false);
        frame(t, 10, 1, true, false);
        state("zero camera timestamp is valid first image", t, State.UP);
        t.resetDetection();
        frame(t, 20, 1, true, false);
        state("alliance reset cannot reuse previously counted image", t, State.UNKNOWN);
        frame(t, 30, 2, true, false);
        state("alliance reset needs first new image", t, State.UNKNOWN);
        frame(t, 40, 3, true, false);
        state("alliance reset confirms with second new image", t, State.UP);
        frame(t, 50, 0, true, false);
        state("camera restart resets confirmation", t, State.UNKNOWN);
        frame(t, 60, 1, true, false);
        state("camera restart recovers on second image", t, State.UP);
        frame(t, 400, 2, true, false);
        state("long loop/camera gap resets evidence before new frame", t, State.UNKNOWN);
        frame(t, 410, 3, true, false);
        state("long gap recovery needs another image", t, State.UP);
        HiveVisionTracker2026 missing = tracker();
        frame(missing, 0, 10, false, true);
        frame(missing, 400, 11, false, true);
        state("long gap cannot count as continuous negative observation", missing, State.UNKNOWN);
    }
    private static void liveTuningAndInvalidSettings() {
        HiveVisionTracker2026 t = tracker();
        t.configure(3, 250, .25);
        frame(t, 0, 100, true, false); frame(t, 10, 101, true, false);
        state("live confirmation frame setting honored", t, State.UNKNOWN);
        frame(t, 20, 102, true, false);
        state("third image confirms", t, State.UP);
        t.configure(3, 50, .25);
        frame(t, 71, 102, true, false);
        state("live shorter freeze timeout honored", t, State.UNKNOWN);
        t.configure(1, 250, 0);
        frame(t, 80, 103, true, false);
        state("single-frame configuration supported", t, State.UP);
        frame(t, 90, 104, false, true);
        state("zero debounce supported", t, State.DOWN);
        expectBad("bad pipeline", () -> new HiveVisionTracker2026(10, 2, 250, .25));
        expectBad("bad frame count", () -> t.configure(0, 250, .25));
        expectBad("bad freshness limit", () -> t.configure(2, 0, .25));
        expectBad("overflowing freshness limit", () -> t.configure(2, Long.MAX_VALUE, .25));
        expectBad("negative absence debounce", () -> t.configure(2, 250, -1));
        expectBad("NaN absence debounce", () -> t.configure(2, 250, Double.NaN));
    }
    private static void expectBad(String name, Runnable action) {
        boolean rejected = false;
        try { action.run(); } catch (IllegalArgumentException expected) { rejected = true; }
        check(name, rejected);
    }
    private static void check(String name, boolean condition) {
        checks++;
        if (!condition) throw new AssertionError(name);
    }
}

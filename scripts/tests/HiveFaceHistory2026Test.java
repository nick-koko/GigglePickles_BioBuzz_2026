import org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026;
import org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026.Face;
import org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026.Evidence;
import org.firstinspires.ftc.teamcode.util.HiveVisionTracker2026.State;

public final class HiveFaceHistory2026Test {
    private static int checks;
    public static void main(String[] args) {
        pairedHistory();
        onlyPositiveConfirmedFramesRefreshHistory();
        System.out.println("Passed " + checks + " hive face history checks.");
    }
    private static void pairedHistory() {
        HiveFaceHistory2026 h = new HiveFaceHistory2026();
        check("near initially unknown", h.getLastKnownState(Face.NEAR) == State.UNKNOWN);
        check("far initially unknown", h.getLastKnownState(Face.FAR) == State.UNKNOWN);
        check("unknown age unavailable", Double.isNaN(h.getAgeSeconds(0)));
        check("no initial evidence", h.getEvidence(Face.NEAR) == Evidence.NONE);
        h.observeUp(Face.NEAR, 30, 1_000_000_000L);
        check("near positive observation remembered", h.getLastKnownState(Face.NEAR) == State.UP);
        check("opposite face inferred down", h.getLastKnownState(Face.FAR) == State.DOWN);
        check("near evidence is direct", h.getEvidence(Face.NEAR) == Evidence.TAG_OBSERVED_UP);
        check("far evidence is inferred", h.getEvidence(Face.FAR) == Evidence.OPPOSITE_FACE_INFERRED_DOWN);
        check("initial observation change counted", h.getChangeCount() == 1);
        check("timestamp recorded", h.getObservedNanos() == 1_000_000_000L);
        check("tag recorded", h.getObservedTagId() == 30);
        check("age continues without further observations", h.getAgeSeconds(6_000_000_000L) == 5);
        Face robotFace = HiveFaceHistory2026.faceForRobotY(120, 72);
        check("crossing divider selects FAR", robotFace == Face.FAR);
        check("crossing divider retains prior inference", h.getLastKnownState(robotFace) == State.DOWN);
        check("crossing divider does not refresh timestamp", h.getAgeSeconds(6_000_000_000L) == 5);
        h.observeUp(Face.NEAR, 31, 7_000_000_000L);
        check("repeat observation refreshes age", h.getAgeSeconds(8_000_000_000L) == 1);
        check("repeat same state does not flood change events", h.getChangeCount() == 1);
        h.observeUp(Face.FAR, 32, 9_000_000_000L);
        check("new far UP replaces earlier far DOWN", h.getLastKnownState(Face.FAR) == State.UP);
        check("new far UP infers near DOWN", h.getLastKnownState(Face.NEAR) == State.DOWN);
        check("evidence changes with tip", h.getEvidence(Face.FAR) == Evidence.TAG_OBSERVED_UP
                && h.getEvidence(Face.NEAR) == Evidence.OPPOSITE_FACE_INFERRED_DOWN);
        check("tip change counted", h.getChangeCount() == 2);
        check("age can outlive current camera freshness", h.getAgeSeconds(120_000_000_000L) == 111);
        HiveFaceHistory2026 otherAlliance = new HiveFaceHistory2026();
        otherAlliance.observeUp(Face.NEAR, 38, 10_000_000_000L);
        check("alliance histories stay independent", h.getLastKnownState(Face.NEAR) == State.DOWN
                && otherAlliance.getLastKnownState(Face.NEAR) == State.UP);
        check("near definition", HiveFaceHistory2026.faceForRobotY(12, 72) == Face.NEAR);
        check("exact divider remains ambiguous", HiveFaceHistory2026.faceForRobotY(72, 72) == Face.UNKNOWN);
        check("invalid robot Y remains unknown", HiveFaceHistory2026.faceForRobotY(Double.NaN, 72) == Face.UNKNOWN);
        check("unidentified face has no state", h.getLastKnownState(Face.UNKNOWN) == State.UNKNOWN);
        check("unknown opposite stays unknown", Face.UNKNOWN.opposite() == Face.UNKNOWN);
        boolean rejected = false;
        try { h.observeUp(Face.UNKNOWN, 30, 0); } catch (IllegalArgumentException expected) { rejected = true; }
        check("ambiguous face cannot rewrite history", rejected && h.getLastKnownState(Face.FAR) == State.UP);
    }
    private static void onlyPositiveConfirmedFramesRefreshHistory() {
        HiveFaceHistory2026 history = new HiveFaceHistory2026();
        org.firstinspires.ftc.teamcode.util.HiveVisionTracker2026 tracker =
                new org.firstinspires.ftc.teamcode.util.HiveVisionTracker2026(0, 2, 250, .25);
        boolean fresh = tracker.update(0, true, 0, 100, true, false);
        check("one frame cannot establish face history", !history.observeConfirmedFrame(tracker, fresh, Face.NEAR, 30, 0));
        fresh = tracker.update(10_000_000L, true, 0, 101, true, false);
        check("unidentified face cannot establish history", !history.observeConfirmedFrame(tracker, fresh, Face.UNKNOWN, 30, 10_000_000L));
        check("confirmed and identified UP records history", history.observeConfirmedFrame(tracker, fresh, Face.NEAR, 30, 10_000_000L));
        fresh = tracker.update(20_000_000L, true, 0, 101, true, false);
        check("duplicate frame cannot refresh history", !history.observeConfirmedFrame(tracker, fresh, Face.NEAR, 30, 20_000_000L));
        check("last observation time remains unchanged", history.getObservedNanos() == 10_000_000L);
        fresh = tracker.update(30_000_000L, true, 0, 102, false, true);
        check("UP retained during brief loss is not new evidence", tracker.getState() == State.UP
                && !history.observeConfirmedFrame(tracker, fresh, Face.NEAR, 30, 30_000_000L));
        tracker.update(150_000_000L, true, 0, 103, false, true);
        fresh = tracker.update(280_000_000L, true, 0, 104, false, true);
        check("no-tag DOWN inference cannot flip remembered face states", tracker.getState() == State.DOWN
                && !history.observeConfirmedFrame(tracker, fresh, Face.FAR, 30, 280_000_000L));
        check("absence preserves last positive evidence", history.getLastKnownState(Face.NEAR) == State.UP
                && history.getObservedNanos() == 10_000_000L);
        fresh = tracker.update(540_000_000L, true, 0, 104, true, false);
        check("frozen image cannot refresh history", !history.observeConfirmedFrame(tracker, fresh, Face.FAR, 30, 540_000_000L));
        check("camera loss retains paired historical states", history.getLastKnownState(Face.FAR) == State.DOWN);
        fresh = tracker.update(550_000_000L, true, 1, 105, true, false);
        check("wrong pipeline cannot refresh history", !history.observeConfirmedFrame(tracker, fresh, Face.FAR, 30, 550_000_000L));
        tracker.resetDetection();
        fresh = tracker.update(560_000_000L, true, 0, 106, true, false);
        check("first frame from opposite face not confirmed", !history.observeConfirmedFrame(tracker, fresh, Face.FAR, 32, 560_000_000L));
        fresh = tracker.update(570_000_000L, true, 0, 107, true, false);
        check("confirmed opposite UP replaces pair", history.observeConfirmedFrame(tracker, fresh, Face.FAR, 32, 570_000_000L));
        check("paired states now reversed", history.getLastKnownState(Face.NEAR) == State.DOWN
                && history.getLastKnownState(Face.FAR) == State.UP);
    }
    private static void check(String message, boolean value) {
        checks++;
        if (!value) throw new AssertionError(message);
    }
}

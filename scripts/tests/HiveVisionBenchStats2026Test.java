import org.firstinspires.ftc.teamcode.util.HiveVisionBenchStats2026;

/** Lighting comparisons must count camera images rather than repeated OpMode loops. */
public final class HiveVisionBenchStats2026Test {
    private static int checks;
    public static void main(String[] args) {
        HiveVisionBenchStats2026 s = new HiveVisionBenchStats2026();
        s.reset(0, 5);
        check("no images has no fabricated detection percentage", Double.isNaN(s.getDetectionPercent()));
        check("zero duration has no fabricated frame rate", Double.isNaN(s.getImagesPerSecond(0)));
        check("baseline image is not counted on reset", !s.recordFrame(0, 5, true));
        check("new image counted", s.recordFrame(100_000_000L, 6, true));
        for (int i=0; i<100; i++) check("repeated loop cannot count same image", !s.recordFrame(150_000_000L, 6, true));
        check("100 duplicates leave one image", s.getFrames() == 1 && s.getTagFrames() == 1);
        check("visible image fraction", s.getDetectionPercent() == 100);
        s.recordFrame(200_000_000L, 7, false);
        s.recordFrame(300_000_000L, 8, false);
        check("misses counted as images", s.getFrames() == 3 && s.getTagFrames() == 1);
        check("current no-tag gap grows", near(s.getCurrentGapSeconds(700_000_000L), .5));
        check("longest gap includes open gap", near(s.getLongestGapSeconds(700_000_000L), .5));
        s.recordFrame(800_000_000L, 9, true);
        check("tag recovery closes gap", s.getCurrentGapSeconds(900_000_000L) == 0);
        check("closed gap is retained", near(s.getLongestGapSeconds(900_000_000L), .6));
        check("correct proportion despite duplicate loops", s.getDetectionPercent() == 50);
        check("frame rate measures accepted images over time", s.getImagesPerSecond(1_000_000_000L) == 4);
        // A camera freeze cannot look like more successful observations.
        s.recordFrame(5_000_000_000L, 9, true);
        check("freeze does not inflate frame count", s.getFrames() == 4);
        check("freeze lowers received image rate", near(s.getImagesPerSecond(5_000_000_000L), .8));
        // Filter/alliance/face comparison starts a new window without replaying an old image.
        s.reset(5_000_000_000L, 9);
        check("reset clears all counts", s.getFrames() == 0 && s.getTagFrames() == 0);
        check("reset clears gap history", s.getLongestGapSeconds(5_000_000_000L) == 0);
        check("same pre-reset image remains ignored", !s.recordFrame(5_100_000_000L, 9, false));
        s.recordFrame(5_200_000_000L, 10, false);
        check("new comparison starts with independent misses", s.getDetectionPercent() == 0);
        s.recordFrame(5_300_000_000L, 11, true);
        check("new comparison has independent detection rate", s.getDetectionPercent() == 50);
        check("new comparison has independent gap", near(s.getLongestGapSeconds(5_400_000_000L), .1));
        check("out-of-order counters ignored", !s.recordFrame(5_500_000_000L, 10, false));
        System.out.println("Passed " + checks + " hive bench statistics checks.");
    }
    private static boolean near(double actual, double expected) { return Math.abs(actual-expected) < 1e-8; }
    private static void check(String name, boolean condition) {
        checks++;
        if (!condition) throw new AssertionError(name);
    }
}

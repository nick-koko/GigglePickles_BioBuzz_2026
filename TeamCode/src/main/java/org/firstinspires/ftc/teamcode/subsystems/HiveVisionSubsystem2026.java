package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.util.HiveVisionTracker2026;
import org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026;
import org.firstinspires.ftc.teamcode.util.HiveFaceHistory2026.Face;
import java.util.EnumMap;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Objects;
import java.util.function.DoubleSupplier;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.ftc.ActiveOpMode;

/**
 * Reports selected-alliance hive visibility and retains paired NEAR/FAR last-known states.
 * Tag visibility confirms the face toward the robot UP, even if a tag is on the opposite panel.
 * Absence infers current-view DOWN only with a confirmed clear view; history retains positive observations.
 * Horizontal offset is the X axis (tx); vertical offset is the Y axis (ty).
 */
@Configurable
public final class HiveVisionSubsystem2026 implements Subsystem {
    public static final HiveVisionSubsystem2026 INSTANCE = new HiveVisionSubsystem2026();

    public enum HiveState { UNKNOWN, UP, DOWN }

    public static final int RED_HIVE_FIRST_TAG_ID = 30;
    public static final int RED_HIVE_LAST_TAG_ID = 37;
    public static final int BLUE_HIVE_FIRST_TAG_ID = 38;
    public static final int BLUE_HIVE_LAST_TAG_ID = 45;

    public static String LIMELIGHT_NAME = "limelight";
    // Selected once at Init. Configure this as an AprilTag pipeline on the camera.
    public static int PIPELINE_INDEX = 0;
    // Older frames mean the camera stopped updating; report UNKNOWN instead of guessing.
    public static long MAX_RESULT_STALENESS_MS = 250L;
    // New frames in a row that must show one of our tags before reporting UP.
    public static int UP_CONFIRM_FRAMES = 2;
    // Time with none of our tags in view before reporting DOWN.
    public static double DOWN_CONFIRM_SECONDS = 0.25;
    // Bench/testing assumption only. Future paths should use setClearHiveView() at known viewing locations.
    public static boolean ASSUME_CLEAR_HIVE_VIEW = false;
    // Tag visibility indicates the face toward the robot is UP, regardless of which panel's tag was seen.
    // Robot Y labels that face: NEAR below the divider, FAR above. Tag IDs select alliance, not face.
    public static double HIVE_FACE_Y_SPLIT_INCHES = 72.0;

    private Limelight3A limelight;
    private HiveVisionTracker2026 tracker;
    private final EnumMap<GlobalRobotData.COLOR, HiveFaceHistory2026> faceHistory =
            new EnumMap<>(GlobalRobotData.COLOR.class);
    private DoubleSupplier robotYSupplier;
    private double robotY = Double.NaN;
    private Face currentFace = Face.UNKNOWN;
    private HiveState state = HiveState.UNKNOWN;
    private GlobalRobotData.COLOR trackedAlliance;
    private boolean clearHiveView;
    private int actualPipeline = -1;
    private long resultAgeMs = -1, transportAgeMs = -1;
    private int stateChangeCount;
    private int tagId = -1;
    private double txDegrees = Double.NaN;
    private double tyDegrees = Double.NaN;
    private boolean benchMode, benchClearView;
    private List<VisibleTag> visibleTags = Collections.emptyList();
    private int ignoredTagCount;
    private long acceptedFrameCount;
    private double captureLatencyMs = Double.NaN, targetingLatencyMs = Double.NaN;

    /** Cached results from one usable camera image; areas use Limelight's reported units. */
    public static final class VisibleTag {
        public final int id;
        public final double txDegrees, tyDegrees, area;
        private VisibleTag(LLResultTypes.FiducialResult tag) {
            id = tag.getFiducialId();
            txDegrees = tag.getTargetXDegrees();
            tyDegrees = tag.getTargetYDegrees();
            area = tag.getTargetArea();
        }
    }

    private HiveVisionSubsystem2026() {}

    /** Standalone camera fixture. Does not initialize any robot motor, servo, or odometry subsystem. */
    public static HiveVisionSubsystem2026 createBenchVision(HardwareMap hardwareMap) {
        HiveVisionSubsystem2026 bench = new HiveVisionSubsystem2026();
        bench.benchMode = true;
        bench.initialize(hardwareMap);
        return bench;
    }

    @Override
    public void initialize() {
        initialize(ActiveOpMode.hardwareMap());
    }

    private void initialize(HardwareMap hardwareMap) {
        if (LIMELIGHT_NAME == null || LIMELIGHT_NAME.trim().isEmpty()) {
            throw new IllegalArgumentException("HiveVision LIMELIGHT_NAME must be set");
        }
        if (GlobalRobotData.allianceSide == null) throw new IllegalArgumentException("HiveVision alliance must be set");
        if (!Double.isFinite(HIVE_FACE_Y_SPLIT_INCHES)) throw new IllegalArgumentException("Hive face Y split must be finite");
        tracker = new HiveVisionTracker2026(PIPELINE_INDEX, UP_CONFIRM_FRAMES,
                MAX_RESULT_STALENESS_MS, DOWN_CONFIRM_SECONDS);
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.start();
        state = HiveState.UNKNOWN;
        stateChangeCount = 0;
        faceHistory.clear();
        for (GlobalRobotData.COLOR color : GlobalRobotData.COLOR.values()) {
            faceHistory.put(color, new HiveFaceHistory2026());
        }
        robotYSupplier = null;
        robotY = Double.NaN;
        currentFace = Face.UNKNOWN;
        trackedAlliance = GlobalRobotData.allianceSide;
        clearHiveView = false;
        actualPipeline = -1;
        resultAgeMs = transportAgeMs = -1;
        acceptedFrameCount = 0;
        captureLatencyMs = targetingLatencyMs = Double.NaN;
        clearTag();
    }

    @Override
    public void periodic() {
        tracker.configure(UP_CONFIRM_FRAMES, MAX_RESULT_STALENESS_MS, DOWN_CONFIRM_SECONDS);
        GlobalRobotData.COLOR alliance = GlobalRobotData.allianceSide;
        if (alliance == null) throw new IllegalArgumentException("HiveVision alliance must be set");
        if (robotYSupplier == null) {
            throw new IllegalStateException("HiveVision requires setRobotYSupplier() in the opmode onInit");
        }
        if (alliance != trackedAlliance) {
            trackedAlliance = alliance;
            clearHiveView = false;
            tracker.resetDetection();
            clearTag();
            setState(HiveState.UNKNOWN);
        }
        robotY = robotYSupplier.getAsDouble();
        Face nextFace = HiveFaceHistory2026.faceForRobotY(robotY, HIVE_FACE_Y_SPLIT_INCHES);
        if (nextFace != currentFace) {
            currentFace = nextFace;
            clearHiveView = false;
            // The two confirmations must belong to one physical face. History survives crossing.
            tracker.resetDetection();
            clearTag();
            setState(HiveState.UNKNOWN);
        }

        LLResult result = limelight.getLatestResult();
        transportAgeMs = limelight.getTimeSinceLastUpdate();
        resultAgeMs = result == null ? -1 : result.getStaleness();
        actualPipeline = result == null ? -1 : result.getPipelineIndex();
        boolean transportFresh = result != null && transportAgeMs >= 0
                && transportAgeMs <= MAX_RESULT_STALENESS_MS && resultAgeMs >= 0
                && resultAgeMs <= MAX_RESULT_STALENESS_MS;
        LLResultTypes.FiducialResult best = transportFresh && actualPipeline == tracker.getExpectedPipeline()
                && result.isValid() ? largestAllianceTag(result, alliance) : null;
        long now = System.nanoTime();
        boolean newFrame = tracker.update(now, transportFresh, actualPipeline,
                result == null ? Double.NaN : result.getTimestamp(), best != null,
                isClearHiveView());
        setState(HiveState.valueOf(tracker.getState().name()));
        if (newFrame && best != null) {
            tagId = best.getFiducialId();
            txDegrees = best.getTargetXDegrees();
            tyDegrees = best.getTargetYDegrees();
        } else if (newFrame || !tracker.isFrameUsable()) {
            clearTag();
        }
        if (newFrame) {
            acceptedFrameCount++;
            captureLatencyMs = result.getCaptureLatency();
            targetingLatencyMs = result.getTargetingLatency();
            if (benchMode) {
                List<VisibleTag> tags = new ArrayList<>();
                ignoredTagCount = 0;
                if (result.isValid()) for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    if (isAllianceTag(tag.getFiducialId(), alliance)) tags.add(new VisibleTag(tag));
                    else ignoredTagCount++;
                }
                visibleTags = Collections.unmodifiableList(tags);
            }
        }
        HiveFaceHistory2026 history = history();
        int changes = history.getChangeCount();
        history.observeConfirmedFrame(tracker, newFrame, currentFace, tagId, now);
        if (changes != history.getChangeCount()) stateChangeCount++; // Log inferred face changes too.
    }

    private static LLResultTypes.FiducialResult largestAllianceTag(LLResult result, GlobalRobotData.COLOR alliance) {
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (!isAllianceTag(tag.getFiducialId(), alliance)) continue;
            if (best == null || tag.getTargetArea() > best.getTargetArea()) best = tag;
        }
        return best;
    }

    private static boolean isAllianceTag(int id, GlobalRobotData.COLOR alliance) {
        return alliance == GlobalRobotData.COLOR.RED
                ? id >= RED_HIVE_FIRST_TAG_ID && id <= RED_HIVE_LAST_TAG_ID
                : id >= BLUE_HIVE_FIRST_TAG_ID && id <= BLUE_HIVE_LAST_TAG_ID;
    }

    /** Assert only while the camera has a useful, unobstructed view of this alliance's hive. */
    public void setClearHiveView(boolean clear) { clearHiveView = clear; }
    /** Fixture input, applied on every image even after alliance/field-half changes. */
    public void setBenchClearHiveView(boolean clear) {
        if (!benchMode) throw new IllegalStateException("Bench view control requires createBenchVision()");
        benchClearView = clear;
    }
    /** Called during opmode Init. Read the same cached field pose used for shooting. */
    public void setRobotYSupplier(DoubleSupplier supplier) {
        robotYSupplier = Objects.requireNonNull(supplier, "HiveVision robot Y supplier is required");
    }
    private HiveFaceHistory2026 history() { return faceHistory.get(trackedAlliance); }
    public Face getCurrentShootingFace() { return currentFace; }
    /** Historical evidence, which can be old even when current vision is UNKNOWN. */
    public HiveState getLastKnownState(Face face) {
        return HiveState.valueOf(history().getLastKnownState(face).name());
    }
    public HiveState getCurrentFaceLastKnownState() { return getLastKnownState(currentFace); }
    public HiveFaceHistory2026.Evidence getLastKnownEvidence(Face face) { return history().getEvidence(face); }
    public double getLastKnownStateAgeSeconds() { return history().getAgeSeconds(System.nanoTime()); }
    public Face getLastObservedUpFace() { return history().getLastObservedUpFace(); }
    public long getLastObservationNanos() { return history().getObservedNanos(); }
    public int getLastObservedTagId() { return history().getObservedTagId(); }
    public List<VisibleTag> getVisibleTags() { return visibleTags; }
    public int getIgnoredTagCount() { return ignoredTagCount; }
    public long getAcceptedFrameCount() { return acceptedFrameCount; }
    public double getCameraFrameAgeMs() { return tracker.getFrameAgeMs(); }
    public long getResultAgeMs() { return resultAgeMs; }
    public int getActualPipeline() { return actualPipeline; }
    public int getExpectedPipeline() { return tracker.getExpectedPipeline(); }
    public double getCaptureLatencyMs() { return captureLatencyMs; }
    public double getTargetingLatencyMs() { return targetingLatencyMs; }
    public boolean isClearHiveView() { return benchMode ? benchClearView : clearHiveView || ASSUME_CLEAR_HIVE_VIEW; }

    private void clearTag() {
        tagId = -1;
        txDegrees = Double.NaN;
        tyDegrees = Double.NaN;
        visibleTags = Collections.emptyList();
        ignoredTagCount = 0;
    }

    private void setState(HiveState next) {
        if (state == next) return;
        state = next;
        stateChangeCount++;
    }

    public HiveState getHiveState() { return state; }
    public boolean isOurSideUp() { return state == HiveState.UP; }
    /** -1 when none of our tags is in the latest frame. */
    public int getTagId() { return tagId; }
    /** Horizontal (X axis) offset of our tag; NaN when none is in view. */
    public double getTxDegrees() { return txDegrees; }
    /** Vertical (Y axis) offset of our tag; NaN when none is in view. */
    public double getTyDegrees() { return tyDegrees; }
    /** Current observation changes or a newly established/reversed last-known face pair. */
    public int getStateChangeCount() { return stateChangeCount; }

    public String describe() {
        return "state=" + state + " alliance=" + trackedAlliance + " tag=" + tagId
                + " tx_deg=" + txDegrees + " ty_deg=" + tyDegrees
                + " reason=" + tracker.getReason() + " pipeline=" + actualPipeline
                + " expected_pipeline=" + tracker.getExpectedPipeline()
                + " camera_timestamp_ms=" + tracker.getCameraTimestamp()
                + " camera_frame_age_ms=" + tracker.getFrameAgeMs()
                + " result_age_ms=" + resultAgeMs + " transport_age_ms=" + transportAgeMs
                + " clear_hive_view=" + isClearHiveView()
                + " face_assignment=ROBOT_Y robot_y_in=" + robotY + " shooting_face=" + currentFace
                + " near_last_known=" + getLastKnownState(Face.NEAR)
                + " near_evidence=" + getLastKnownEvidence(Face.NEAR)
                + " far_last_known=" + getLastKnownState(Face.FAR)
                + " far_evidence=" + getLastKnownEvidence(Face.FAR)
                + " last_observed_up_face=" + getLastObservedUpFace()
                + " last_observed_tag=" + getLastObservedTagId()
                + " last_observation_nanos=" + getLastObservationNanos()
                + " last_observation_age_s=" + getLastKnownStateAgeSeconds();
    }

    public void stop() { limelight.stop(); }

    public void addTelemetry(Telemetry telemetry) {
        boolean red = trackedAlliance == GlobalRobotData.COLOR.RED;
        telemetry.addData("Hive current observation", "%s  [%s tags %d-%d]", state, trackedAlliance,
                red ? RED_HIVE_FIRST_TAG_ID : BLUE_HIVE_FIRST_TAG_ID,
                red ? RED_HIVE_LAST_TAG_ID : BLUE_HIVE_LAST_TAG_ID);
        telemetry.addData("Hive observation", tracker.getReason());
        telemetry.addData("Hive pipeline actual / expected", "%d / %d", actualPipeline, tracker.getExpectedPipeline());
        telemetry.addData("Hive frame / result age (ms)", "%.0f / %d", tracker.getFrameAgeMs(), resultAgeMs);
        telemetry.addData("Hive DOWN inference clear view", isClearHiveView());
        telemetry.addData("Hive shooting face (robot Y)", "%s  [Y=%.1f, split=%.1f]", currentFace, robotY, HIVE_FACE_Y_SPLIT_INCHES);
        telemetry.addData("Hive NEAR last known", "%s  [%s]", getLastKnownState(Face.NEAR), getLastKnownEvidence(Face.NEAR));
        telemetry.addData("Hive FAR last known", "%s  [%s]", getLastKnownState(Face.FAR), getLastKnownEvidence(Face.FAR));
        telemetry.addData("Hive last positive observation", "%s  tag %d  age %.2f s", getLastObservedUpFace(),
                getLastObservedTagId(), getLastKnownStateAgeSeconds());
        if (tagId < 0) {
            telemetry.addData("Hive tag", "none of ours in view");
        } else {
            telemetry.addData("Hive tag", "ID %d  tx %.2f deg  ty %.2f deg", tagId, txDegrees, tyDegrees);
        }
    }
}

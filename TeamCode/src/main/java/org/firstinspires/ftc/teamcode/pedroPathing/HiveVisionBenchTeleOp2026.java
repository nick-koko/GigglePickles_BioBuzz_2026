package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem2026;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem2026.VisibleTag;
import org.firstinspires.ftc.teamcode.util.HiveVisionBenchStats2026;
import java.util.StringJoiner;

/** Control Hub and Limelight only. The fixture's field half is chosen by the operator. */
@TeleOp(name = "Hive Vision Bench 2026", group = "Test")
public final class HiveVisionBenchTeleOp2026 extends OpMode {
    private HiveVisionSubsystem2026 hive;
    private final HiveVisionBenchStats2026 stats = new HiveVisionBenchStats2026();
    private GlobalRobotData.COLOR previousAlliance;
    private boolean farSide, clearView = true, initialized;

    @Override public void init() {
        previousAlliance = GlobalRobotData.allianceSide;
        GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;
        hive = HiveVisionSubsystem2026.createBenchVision(hardwareMap);
        hive.setRobotYSupplier(() -> HiveVisionSubsystem2026.HIVE_FACE_Y_SPLIT_INCHES + (farSide ? 36 : -36));
        stats.reset(System.nanoTime(), hive.getAcceptedFrameCount());
        telemetry.setMsTransmissionInterval(100);
        initialized = true;
    }
    @Override public void init_loop() { updateBench(); }
    @Override public void loop() { updateBench(); }

    private void updateBench() {
        boolean changed = false;
        if (gamepad1.xWasPressed() && GlobalRobotData.allianceSide != GlobalRobotData.COLOR.BLUE) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.BLUE;
            changed = true;
        } else if (gamepad1.bWasPressed() && GlobalRobotData.allianceSide != GlobalRobotData.COLOR.RED) {
            GlobalRobotData.allianceSide = GlobalRobotData.COLOR.RED;
            changed = true;
        }
        if (gamepad1.dpadUpWasPressed() && !farSide) { farSide = true; changed = true; }
        if (gamepad1.dpadDownWasPressed() && farSide) { farSide = false; changed = true; }
        if (gamepad1.aWasPressed()) { clearView = !clearView; changed = true; }
        if (gamepad1.yWasPressed()) changed = true;
        long now = System.nanoTime();
        if (changed) stats.reset(now, hive.getAcceptedFrameCount());
        hive.setBenchClearHiveView(clearView);
        hive.periodic();
        stats.recordFrame(now, hive.getAcceptedFrameCount(), !hive.getVisibleTags().isEmpty());

        telemetry.addData("Alliance  X=BLUE / B=RED", GlobalRobotData.allianceSide);
        telemetry.addData("Field side  D-pad UP=FAR / DOWN=NEAR", "%s (Y %s %.1f)",
                farSide ? "FAR" : "NEAR", farSide ? "above" : "below", HiveVisionSubsystem2026.HIVE_FACE_Y_SPLIT_INCHES);
        telemetry.addData("A: camera has clear hive view", clearView ? "YES: missing tags may mean DOWN" : "NO: missing tags become UNKNOWN");
        hive.addTelemetry(telemetry);
        StringJoiner ids = new StringJoiner(", ");
        for (VisibleTag tag : hive.getVisibleTags()) ids.add(Integer.toString(tag.id));
        telemetry.addData("Our tags visible", ids.length() == 0 ? "none" : ids.toString());
        telemetry.addData("Other tags ignored", hive.getIgnoredTagCount());
        for (VisibleTag tag : hive.getVisibleTags()) {
            telemetry.addData("Tag " + tag.id, "tx %.2f deg  ty %.2f deg  area %.4f",
                    tag.txDegrees, tag.tyDegrees, tag.area);
        }
        telemetry.addData("Capture / targeting latency (ms)", "%.1f / %.1f", hive.getCaptureLatencyMs(), hive.getTargetingLatencyMs());
        telemetry.addData("Since reset: seconds / new images", "%.1f / %d", stats.getElapsedSeconds(now), stats.getFrames());
        telemetry.addData("New images received per second", "%.1f", stats.getImagesPerSecond(now));
        if (stats.getFrames() == 0) telemetry.addData("Images with our tags", "waiting for usable images");
        else telemetry.addData("Images with our tags", "%.1f%%  (%d / %d)", stats.getDetectionPercent(), stats.getTagFrames(), stats.getFrames());
        telemetry.addData("No-tag gap current / longest (s)", "%.2f / %.2f", stats.getCurrentGapSeconds(now), stats.getLongestGapSeconds(now));
        telemetry.addLine("Y: reset statistics. Alliance, field side, and view changes also reset statistics.");
        telemetry.addLine("Controls work during Init and Play. Camera settings use the normal hive pipeline.");
        telemetry.update();
    }
    @Override public void stop() {
        if (initialized) {
            hive.stop();
            GlobalRobotData.allianceSide = previousAlliance;
        }
    }
}

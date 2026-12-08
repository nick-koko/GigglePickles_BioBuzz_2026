package org.firstinspires.ftc.teamcode.logging;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.TreeMap;
import java.util.UUID;

/** Operator-kept tuning volleys. Capture is in memory; a worker exports without blocking control. */
public final class ShotTuningRecorder2026 implements AutoCloseable {
    private static final int MAX_SAMPLES = 500;
    private static final String HEADER = "capture_id,sequence_id,shot_start_epoch_ms,robot_x_in,robot_y_in,"
            + "robot_heading_deg,distance_in,target_x_in,target_y_in,requested_flywheel_rpm,"
            + "intake_power,transfer_power,feeder_power,measured_flywheel_rpm_at_request,"
            + "battery_v_at_request,tracked_balls_at_request,feed_seconds,gate_delay_seconds";

    /** Immutable values from the volley request, not from a later Panels edit/save-button press. */
    public static final class Sample {
        public final int sequenceId, trackedBalls;
        public final long shotStartEpochMs;
        public final double robotX, robotY, headingDegrees, distance, targetX, targetY, rpm;
        public final double intakePower, transferPower, feederPower, measuredRpm, batteryVoltage;
        public final double feedSeconds, gateDelaySeconds;

        public Sample(int sequenceId, long shotStartEpochMs, double robotX, double robotY,
                      double headingDegrees, double distance, double targetX, double targetY, double rpm,
                      double intakePower, double transferPower, double feederPower,
                      double measuredRpm, double batteryVoltage, int trackedBalls,
                      double feedSeconds, double gateDelaySeconds) {
            this.sequenceId = sequenceId;
            this.shotStartEpochMs = shotStartEpochMs;
            this.robotX = robotX;
            this.robotY = robotY;
            this.headingDegrees = headingDegrees;
            this.distance = distance;
            this.targetX = targetX;
            this.targetY = targetY;
            this.rpm = rpm;
            this.intakePower = intakePower;
            this.transferPower = transferPower;
            this.feederPower = feederPower;
            this.measuredRpm = measuredRpm;
            this.batteryVoltage = batteryVoltage;
            this.trackedBalls = trackedBalls;
            this.feedSeconds = feedSeconds;
            this.gateDelaySeconds = gateDelaySeconds;
        }

        private boolean valid() {
            for (double value : new double[]{robotX, robotY, headingDegrees, distance,
                    targetX, targetY, rpm, feedSeconds, gateDelaySeconds})
                if (!Double.isFinite(value)) return false;
            for (double power : new double[]{intakePower, transferPower, feederPower})
                if (!Double.isFinite(power) || power < 0 || power > 1) return false;
            return sequenceId > 0 && shotStartEpochMs > 0 && distance >= 0 && rpm > 0
                    && feedSeconds > 0 && gateDelaySeconds >= 0;
        }

        private String csv(int captureId) {
            return AsyncCsvWriter2026.csv(new Object[]{captureId, sequenceId, shotStartEpochMs,
                    robotX, robotY, headingDegrees, distance, targetX, targetY, rpm,
                    intakePower, transferPower, feederPower, measuredRpm, batteryVoltage,
                    trackedBalls, feedSeconds, gateDelaySeconds});
        }

        public String logNote() {
            return "sequence=" + sequenceId + " robot_x=" + robotX + " robot_y=" + robotY
                    + " distance_in=" + distance + " target_x=" + targetX + " target_y=" + targetY
                    + " rpm=" + rpm + " intake_power=" + intakePower + " transfer_power=" + transferPower
                    + " feeder_power=" + feederPower + " operator_kept=true; not a verified score";
        }
    }

    private final File directory;
    private final Object wakeup = new Object();
    private final List<Sample> samples = new ArrayList<>();
    private final Set<Integer> keptSequences = new HashSet<>();
    private List<Sample> pendingExport;
    private Thread worker;
    private boolean closing, previousKeepDown;
    private int previousRequestId;
    private Sample candidate;
    private boolean completed, invalidated;
    private volatile int exportedCount;
    private volatile String exportError = "";
    private String status = "Shoot a tuning volley, then GP2 Y keeps it";

    public ShotTuningRecorder2026(File directory) { this.directory = directory; }

    public static ShotTuningRecorder2026 newSession(File root) {
        String name = new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US).format(new java.util.Date())
                + "_" + UUID.randomUUID().toString().substring(0, 8);
        return new ShotTuningRecorder2026(new File(root, name));
    }

    /** Consume input changes even outside tuning; held buttons/old requests never queue a keep. */
    public boolean captureRequested(boolean tuning, boolean keepDown, int requestId) {
        boolean edge = keepDown && !previousKeepDown;
        boolean panelRequest = requestId != previousRequestId;
        resetCaptureInputs(keepDown, requestId);
        return tuning && (edge || panelRequest);
    }

    public void resetCaptureInputs(boolean keepDown, int requestId) {
        previousKeepDown = keepDown;
        previousRequestId = requestId;
    }

    public void stage(Sample sample) {
        candidate = sample != null && sample.valid() ? sample : null;
        completed = invalidated = false;
        status = candidate == null ? "Not captured: invalid tuning data"
                : "Testing volley " + candidate.sequenceId + "; wait for feed to finish";
    }

    /** A new non-tuning volley must not leave the previous tuning candidate selected. */
    public void discardPending() { candidate = null; completed = invalidated = false; }

    /** Changing aim/RPM/mode mid-volley makes the initial calibration request ambiguous. */
    public void observeSettings(boolean tuning, double rpm, double targetX, double targetY) {
        if (candidate != null && !completed && !invalidated
                && (!tuning || candidate.rpm != rpm || candidate.targetX != targetX || candidate.targetY != targetY)) {
            invalidated = true;
            status = "Aim/RPM changed during volley; shoot again before keeping";
        }
    }

    public void finishVolley(int sequenceId, String reason) {
        if (candidate == null || candidate.sequenceId != sequenceId || completed || invalidated) return;
        if (org.firstinspires.ftc.teamcode.subsystems.ShotSequenceController2026.isNormalCompletionReason(reason)) {
            completed = true;
            status = "Volley " + sequenceId + " ready: GP2 Y keeps tested settings";
        } else {
            invalidated = true;
            status = "Volley cancelled; shoot again before keeping";
        }
    }

    /** Returns the actual accepted sample for optional normal match-log annotation. */
    public Sample keepLastCompleted() {
        synchronized (wakeup) {
            if (closing) { status = "Capture session closed"; return null; }
            if (!exportError.isEmpty()) { status = "Capture export failed; see export status"; return null; }
            if (candidate == null) { status = "Shoot a tuning volley before keeping a point"; return null; }
            if (invalidated) return null;
            if (!completed) { status = "Wait for the current feed to finish, then press again"; return null; }
            if (keptSequences.contains(candidate.sequenceId)) {
                status = "This volley is already kept; shoot another to add a point";
                return null;
            }
            if (samples.size() >= MAX_SAMPLES) { status = "Capture session full; Stop and start a new session"; return null; }
            samples.add(candidate);
            keptSequences.add(candidate.sequenceId);
            // Coalesce exports, never samples: the newest snapshot contains every kept sample.
            pendingExport = new ArrayList<>(samples);
            if (worker == null) {
                worker = new Thread(this::runWriter, "Pickles2026-shot-map-export");
                worker.setDaemon(true);
                worker.setPriority(Thread.MIN_PRIORITY);
                worker.start();
            }
            wakeup.notifyAll();
            status = "Kept volley " + candidate.sequenceId + " at " + candidate.rpm + " RPM; exporting";
            return candidate;
        }
    }

    private void runWriter() {
        try {
            while (true) {
                List<Sample> snapshot;
                synchronized (wakeup) {
                    while (pendingExport == null && !closing) {
                        try { wakeup.wait(); }
                        catch (InterruptedException ignored) { /* Recheck pending export/close. */ }
                    }
                    if (pendingExport == null) return;
                    snapshot = pendingExport;
                    pendingExport = null;
                }
                if (!directory.isDirectory() && !directory.mkdirs() && !directory.isDirectory())
                    throw new IOException("Cannot create " + directory);
                writeSnapshot(snapshot);
                exportedCount = snapshot.size();
            }
        } catch (IOException | RuntimeException exception) {
            exportError = exception.toString(); // Report through telemetry; never stop robot control.
        }
    }

    private void writeSnapshot(List<Sample> snapshot) throws IOException {
        File csv = new File(directory, "samples.csv.tmp");
        try (BufferedWriter writer = open(csv)) {
            writer.write(HEADER); writer.newLine();
            for (int i = 0; i < snapshot.size(); i++) {
                writer.write(snapshot.get(i).csv(i + 1)); writer.newLine();
            }
        }
        File rows = new File(directory, "ShotTableRows.txt.tmp");
        try (BufferedWriter writer = open(rows)) { writer.write(javaRows(snapshot)); }
        replace(csv, new File(directory, "samples.csv"));
        replace(rows, new File(directory, "ShotTableRows.txt"));
    }

    private static BufferedWriter open(File file) throws IOException {
        return new BufferedWriter(new OutputStreamWriter(new FileOutputStream(file), StandardCharsets.UTF_8));
    }

    private static void replace(File staged, File target) throws IOException {
        // Control Hub Android supports rename replacement. Preserve old file + .tmp if it fails.
        if (!staged.renameTo(target)) throw new IOException("Cannot publish " + target + "; staged copy: " + staged);
    }

    static String javaRows(List<Sample> samples) {
        TreeMap<Double, Sample> aim = new TreeMap<>(), shots = new TreeMap<>();
        for (Sample sample : samples) {
            aim.put(sample.robotX == 0 ? 0.0 : sample.robotX, sample);
            shots.put(sample.distance == 0 ? 0.0 : sample.distance, sample);
        }
        StringBuilder text = new StringBuilder("// Operator-kept tuning requests; not verified scoring data.\n")
                .append("// Sorted by input; the latest kept sample wins an EXACT duplicate input.\n")
                .append("// Review nearby/repeated points in samples.csv before using this calibration.\n// Captures contain FINAL commanded RPM and target X/Y. Do not paste these rows over the current maps:\n// distance bonuses, picture blending and regional offsets would otherwise be applied twice.\n// samples.csv is authoritative for position-based import (including target Y).\n\n")
                .append("public static AimPoint[] AIM_POINTS = {\n");
        for (Sample sample : aim.values()) text.append("    new AimPoint(").append(sample.robotX == 0 ? 0.0 : sample.robotX)
                .append(", ").append(sample.targetX).append("), // volley ").append(sample.sequenceId).append('\n');
        text.append("};\n\npublic static Shot[] SHOTS = {\n");
        for (Sample sample : shots.values()) text.append("    new Shot(").append(sample.distance == 0 ? 0.0 : sample.distance)
                .append(", ").append(sample.rpm).append(", ").append(sample.intakePower)
                .append(", ").append(sample.transferPower).append(", ").append(sample.feederPower)
                .append("), // volley ").append(sample.sequenceId).append('\n');
        return text.append("};\n").toString();
    }

    public int getKeptCount() { synchronized (wakeup) { return samples.size(); } }
    public int getExportedCount() { return exportedCount; }
    public String getStatus() { return exportError.isEmpty() ? status : "EXPORT ERROR: " + exportError; }
    public String getExportError() { return exportError; }
    public File getDirectory() { return directory; }

    /** Nonblocking: the writer drains the final accepted snapshot, even if tuning was disabled. */
    @Override public void close() { synchronized (wakeup) { closing = true; wakeup.notifyAll(); } }

    /** Desktop verification only; never wait on the OpMode thread. */
    public boolean awaitClosed(long milliseconds) throws InterruptedException {
        Thread thread;
        synchronized (wakeup) { thread = worker; }
        if (thread == null) return true;
        thread.join(Math.max(1, milliseconds));
        return !thread.isAlive();
    }
}

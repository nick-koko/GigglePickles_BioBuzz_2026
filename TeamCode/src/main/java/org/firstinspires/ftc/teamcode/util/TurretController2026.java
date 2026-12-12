package org.firstinspires.ftc.teamcode.util;

import java.util.ArrayDeque;

/** Turret control and handoff logic. Hardware writes are gated independently of calibration. */
public final class TurretController2026 {
    public enum Mode { CHASSIS_ONLY, FIXED, TRACKING }
    public enum State { DISABLED, WAITING_FOR_PLAY, CENTERING, READY, FAULT }

    public interface Hardware {
        int encoderTicks();
        double absoluteVoltage();
        void writeServos(double left, double right);
    }

    /** Geometry is captured at Init; the subsystem may update the control tuning live. */
    public static final class Config {
        public String hardwareKey = "";
        public double encoderCpr = 4096.0;
        public double encoderRatio = 81.0 / 45.0;
        public double quadSign = -1.0;
        public double absoluteSign = 1.0;
        public double absoluteMaxVoltage = 3.255;
        public double absoluteOffset = 0.0;
        public double minAngle = -130.0;
        public double maxAngle = 130.0;
        public double servoCenter = 0.5;
        public double servoTravel = 355.0;
        public double minServo = 0.0;
        public double maxServo = 1.0;
        public double servoZeroOffset = 0.0;
        public double differential = 2.0;
        public double frontOffset = 0.0;
        public double robotRelativeSign = 1.0;
        public double centerAngle = 0.0;
        public double settleSeconds = 2.0;
        public double timeoutSeconds = 6.0;
        public double maxCenterError = 20.0;
        public double startupAnalogStableSeconds = 0.15;
        public double startupAnalogTolerance = 2.0; // Total spread in turret degrees.
        public double handoffTolerance = 5.0;
        public double handoffConfirmSeconds = 0.15;
        public double readyTolerance = 2.0;
        public double readySpeed = 15.0;
        public int readyLoops = 3;
        public double rateLimit = 532.5;
        public double outerKp = 0.12;
        public double outerKi = 0.0;
        public boolean feedbackSmoothingEnabled = false;
        public double feedbackKd = 0.015;
        public double feedbackDampingMax = 2.0;
        public double feedbackVelocityFilterSeconds = 0.06;
        public double feedbackTrimRate = 40.0;
        // TeleOp trial: extra feedback only in the negative-angle region with observed overshoot.
        public boolean negativeAngleAssistEnabled = false;
        public double negativeAngleAssistGain = 0.25;
        public double negativeAngleAssistMax = 1.0;
        public boolean settledAssistEnabled = false;
        public double settledAssistGain = 0.35;
        public double settledAssistMax = 1.0;
        public double settledAssistDeadband = 0.75;
        public double settledAssistDisagreement = 3.0;
        public double settledAssistDwellSeconds = 0.10;
        public double maxIntegralTrim = 4.0;
        public double integralResetTargetDelta = 5.0;
        public double integralPauseSeconds = 0.30;
        public double integralEncoderDisagreementDegrees = 2.0;
        public double maxTrim = 8.0;
        public double fixedAngle = 0.0;
        public double autonomousAngle = 0.0;
        public boolean encoderFallbackEnabled = true;
        // Bench fixture only: permit sweeping when startup cannot establish an encoder zero.
        public boolean allowStartupServoFallback = false;
        // Explicitly enabled only by the standalone fixture. Never export its references.
        public boolean benchControlsEnabled = false;
        public double encoderDisagreementDegrees = 8.0;
        public double encoderDisagreementSeconds = 0.25;
        public double unreachableSwitchHysteresis = 5.0;

        public double countsPerDegree() { return encoderCpr * encoderRatio / 360.0; }

        private String calibrationKey() {
            return hardwareKey + ":" + encoderCpr + ":" + encoderRatio + ":" + quadSign
                    + ":" + absoluteSign + ":" + absoluteMaxVoltage + ":" + absoluteOffset
                    + ":" + minAngle + ":" + maxAngle + ":" + servoCenter + ":" + servoTravel
                    + ":" + minServo + ":" + maxServo + ":" + servoZeroOffset + ":" + differential
                    + ":" + frontOffset + ":" + robotRelativeSign;
        }

        public void validateFeedbackSmoothing() {
            if (!feedbackSmoothingValid()) throw new IllegalArgumentException("Invalid turret feedback damping/smoothing settings");
        }

        private boolean feedbackSmoothingValid() {
            return Double.isFinite(feedbackKd) && feedbackKd >= 0
                    && Double.isFinite(feedbackDampingMax) && feedbackDampingMax >= 0
                    && Double.isFinite(feedbackVelocityFilterSeconds) && feedbackVelocityFilterSeconds > 0
                    && Double.isFinite(feedbackTrimRate) && feedbackTrimRate > 0;
        }

        private boolean isValid() {
            if (!feedbackSmoothingValid()) return false;
            double[] values = {settledAssistGain, settledAssistMax, settledAssistDeadband, settledAssistDisagreement, settledAssistDwellSeconds, negativeAngleAssistGain, negativeAngleAssistMax, encoderCpr, encoderRatio, quadSign, absoluteSign, absoluteMaxVoltage,
                    absoluteOffset, minAngle, maxAngle, servoCenter, servoTravel, minServo, maxServo,
                    servoZeroOffset, differential, frontOffset, robotRelativeSign, centerAngle,
                    settleSeconds, timeoutSeconds, maxCenterError, handoffTolerance, readyTolerance,
                    readySpeed, rateLimit, outerKp, outerKi, maxIntegralTrim, integralResetTargetDelta,
                    integralPauseSeconds, integralEncoderDisagreementDegrees, maxTrim, fixedAngle, autonomousAngle,
                    encoderDisagreementDegrees, encoderDisagreementSeconds, unreachableSwitchHysteresis,
                    startupAnalogStableSeconds, startupAnalogTolerance, handoffConfirmSeconds};
            for (double value : values) if (!Double.isFinite(value)) return false;
            return settledAssistGain >= 0 && settledAssistMax >= 0 && settledAssistDeadband >= 0
                    && settledAssistDisagreement > 0 && settledAssistDwellSeconds >= 0 && negativeAngleAssistGain >= 0 && negativeAngleAssistMax >= 0 && encoderCpr > 0 && encoderRatio > 0 && servoTravel > 0 && absoluteMaxVoltage > 0
                    && Math.abs(quadSign) == 1 && Math.abs(absoluteSign) == 1
                    && Math.abs(robotRelativeSign) == 1 && minAngle < maxAngle
                    && minServo >= 0 && maxServo <= 1 && minServo < maxServo
                    && centerAngle >= minAngle && centerAngle <= maxAngle
                    && settleSeconds >= 0 && timeoutSeconds > settleSeconds && maxCenterError >= 0
                    && handoffTolerance >= 0 && readyTolerance >= 0 && readySpeed >= 0
                    && startupAnalogStableSeconds > 0 && startupAnalogTolerance > 0 && handoffConfirmSeconds > 0
                    && readyLoops > 0 && rateLimit > 0 && maxTrim >= 0 && outerKi >= 0
                    && maxIntegralTrim >= 0 && integralResetTargetDelta > 0 && integralPauseSeconds >= 0
                    && integralEncoderDisagreementDegrees > 0
                    && encoderDisagreementDegrees > 0 && encoderDisagreementSeconds > 0
                    && unreachableSwitchHysteresis >= 0;
        }
    }

    /** A reference, not an assumption that the turret stopped at this angle. */
    public static final class Snapshot {
        public final String calibrationKey;
        public final int encoderTicks;
        public final double measuredAngle, quadratureOffset, servoOffset, absoluteRaw;
        public final double leftPosition, rightPosition;

        private Snapshot(String key, int ticks, double measured, double quadOffset,
                         double servoOffset, double raw, double left, double right) {
            calibrationKey = key;
            encoderTicks = ticks;
            measuredAngle = measured;
            quadratureOffset = quadOffset;
            this.servoOffset = servoOffset;
            absoluteRaw = raw;
            leftPosition = left;
            rightPosition = right;
        }
    }

    private final Mode mode;
    private final Config config;
    private final Hardware hardware;
    private State state;
    private boolean outputsAllowed, calibrated, autonomous, targetReachable = true;
    private boolean restoredFromAutonomous;
    private boolean startRequested, handoffPending;
    private String status;
    private Snapshot handoff;
    private Snapshot lastGoodSnapshot;
    private int ticks, previousTicks, stableLoops, readyLoops;
    private double measured = Double.NaN, velocity, quadratureOffset, servoOffset;
    private double target, commanded, leftPosition = Double.NaN, rightPosition = Double.NaN;
    private double raw = Double.NaN, centerRawAverage = Double.NaN;
    private double rawVoltage = Double.NaN;
    private double appliedFeedbackTrim;
    private double filteredFeedbackVelocity, feedbackDamping;
    private boolean angleAssistAllowed;
    private double settledAssist, settledCommonError = Double.NaN, settledAssistSince = Double.NaN;
    private String settledAssistState = "DISABLED";
    private double angleAssist, assistPreviousTarget = Double.NaN;
    private double feedbackError = Double.NaN;
    private boolean feedbackTrimLimited;
    private double integralTrim, lastIntegralTrim, integralPreviousTarget = Double.NaN;
    private boolean integralMotionAllowed;
    private double integralPauseStarted = Double.NaN;
    private String integralState = "NOT_READY", integralResetReason = "NONE", calibrationSummary = "";
    private int integralResetCount;
    private double centerRawAnchor = Double.NaN, centerMinDelta, centerMaxDelta;
    private double centerStableSince = Double.NaN, centerLastSample = Double.NaN, centerStableElapsed;
    private int centerAnalogSamples;
    private static final class PhaseSample {
        final double time, phase;
        PhaseSample(double time, double phase) { this.time = time; this.phase = phase; }
    }
    private final ArrayDeque<PhaseSample> centerSamples = new ArrayDeque<>();
    private double handoffCheckStarted, handoffLastSample = Double.NaN;
    private double handoffGoodSince = Double.NaN, handoffBadSince = Double.NaN;
    private double handoffCheckError = Double.NaN;
    private int handoffGoodSamples, handoffBadSamples;
    private double previousTime, centerStarted, fixedStarted;
    // Latched until a fresh Init: never resume trusting a drifting encoder mid-match.
    private boolean servoOnlyFallback;
    private double disagreementStarted = Double.NaN;
    private boolean benchServoOnly, benchZeroCaptured;
    private double benchAnalogAngle = Double.NaN, benchPreviousRaw = Double.NaN;

    public TurretController2026(Mode mode, Config config, Hardware hardware, double now) {
        this.mode = mode;
        this.config = config;
        this.hardware = hardware;
        previousTime = now;
        servoOffset = config.servoZeroOffset;
        state = mode == Mode.CHASSIS_ONLY ? State.DISABLED : State.WAITING_FOR_PLAY;
        status = mode == Mode.CHASSIS_ONLY ? "Chassis aiming; turret hardware unused"
                : "Waiting for Play";
        if (mode != Mode.CHASSIS_ONLY && !config.isValid()) {
            fail("Invalid turret configuration");
        } else if (mode == Mode.TRACKING) {
            ticks = previousTicks = hardware.encoderTicks();
            raw = readRaw();
        }
    }

    /** Queue a reference for passive verification. True means eligible, not yet confirmed. */
    public boolean restore(Snapshot snapshot) {
        clearIntegral("REFERENCE_CHANGE");
        if (mode != Mode.TRACKING || state == State.FAULT || outputsAllowed || snapshot == null) return false;
        ticks = previousTicks = hardware.encoderTicks();
        raw = readRaw();
        if (!config.calibrationKey().equals(snapshot.calibrationKey)) {
            status = "Handoff rejected; calibration will run after Play";
            return false;
        }
        handoff = snapshot;
        calibrated = restoredFromAutonomous = false;
        measured = Double.NaN;
        handoffPending = true;
        handoffCheckStarted = previousTime;
        handoffLastSample = handoffGoodSince = handoffBadSince = Double.NaN;
        handoffGoodSamples = handoffBadSamples = 0;
        checkHandoff(previousTime);
        return true;
    }

    /** Call in autonomous Init, or in teleop only after Play. */
    public void start(double now, boolean autonomous) {
        if (state == State.DISABLED || state == State.FAULT || outputsAllowed || startRequested) return;
        this.autonomous = autonomous;
        startRequested = true;
        update(now); // A pending reference check remains passive, even after Play.
    }

    private void beginOutputs(double now) {
        startRequested = false;
        previousTime = now;
        outputsAllowed = true;
        handoff = null;
        handoffPending = false;
        if (mode == Mode.FIXED) {
            state = State.READY;
            status = "Fixed servo hold (no encoder required)";
            target = commanded = clip(config.fixedAngle, config.minAngle, config.maxAngle);
            fixedStarted = now;
            apply(commanded);
        } else if (calibrated) {
            state = State.READY;
            target = commanded = measured;
            if (autonomous) setTarget(config.autonomousAngle);
            status = "Continuous quadrature reference";
        } else {
            state = State.CENTERING;
            status = "Centering and calibrating";
            centerStarted = now;
            clearCenterWindow();
            target = commanded = config.centerAngle;
            apply(commanded); // Includes the same opposing preload used during normal control.
        }
    }

    /** Bench Play bypasses centering against an old absolute calibration. Init remains passive. */
    public void startBench(double now) {
        requireBench();
        if (state != State.WAITING_FOR_PLAY || outputsAllowed) return;
        update(now);
        if (state == State.FAULT) return;
        outputsAllowed = true;
        benchServoOnly = true;
        state = State.READY;
        status = benchZeroCaptured ? "BENCH servo only; hand-aligned encoder zero retained"
                : "BENCH servo only; align physical zero and capture with B";
        target = commanded = config.centerAngle;
        apply(commanded);
    }

    public void setBenchTuning(double differential, double zeroOffset) {
        requireBench();
        if (!Double.isFinite(differential) || !Double.isFinite(zeroOffset)) {
            throw new IllegalArgumentException("Bench differential and servo zero must be finite");
        }
        config.differential = differential;
        config.servoZeroOffset = servoOffset = zeroOffset;
    }

    /** Declare the current physical position zero. Init only reads; Play preserves held outputs. */
    public boolean captureBenchZero() {
        requireBench();
        boolean passive = state == State.WAITING_FOR_PLAY && !outputsAllowed;
        if (!passive && (!outputsAllowed || state != State.READY || !benchServoOnly
                || Math.abs(target - commanded) > 0.1)) return false;
        int current = hardware.encoderTicks();
        double phase = readRaw();
        if (!Double.isFinite(phase)) return false;
        // With trim off, command - offset is the actual servo mapping being held.
        double nextOffset = passive ? servoOffset : servoOffset - commanded;
        if (!passive) {
            double half = config.differential / 2;
            double nextLeft = clip(config.servoCenter - (clip(half, config.minAngle, config.maxAngle)
                    - nextOffset) / config.servoTravel, config.minServo, config.maxServo);
            double nextRight = clip(config.servoCenter - (clip(-half, config.minAngle, config.maxAngle)
                    - nextOffset) / config.servoTravel, config.minServo, config.maxServo);
            // An endpoint may have clipped one side of the preload. Relabeling it could move it.
            if (Math.abs(nextLeft - leftPosition) > 1e-8 || Math.abs(nextRight - rightPosition) > 1e-8) return false;
        }
        servoOffset = nextOffset;
        config.servoZeroOffset = servoOffset;
        config.absoluteOffset = -config.absoluteSign * phase / config.encoderRatio;
        ticks = previousTicks = current;
        raw = benchPreviousRaw = phase;
        quadratureOffset = quadAngle(current);
        measured = velocity = target = commanded = benchAnalogAngle = 0;
        calibrated = benchZeroCaptured = true;
        servoOnlyFallback = restoredFromAutonomous = false;
        handoff = null;
        disagreementStarted = Double.NaN;
        readyLoops = 0;
        status = passive ? "BENCH encoder zero captured; outputs blocked until Play"
                : "BENCH zero captured; servo only, encoder readings available";
        return true;
    }

    public boolean setBenchEncoderTrim(boolean enabled) {
        requireBench();
        if (enabled && (!benchZeroCaptured || servoOnlyFallback || !Double.isFinite(benchAnalogAngle))) return false;
        benchServoOnly = !enabled;
        readyLoops = 0;
        status = enabled ? "BENCH encoder trim enabled" : "BENCH servo only; encoder trim disabled";
        return true;
    }

    /** After a hand-zero capture, use the independently unwrapped analog angle to correct servo mapping. */
    public boolean learnBenchServoZero() {
        requireBench();
        if (!outputsAllowed || state != State.READY || !benchServoOnly || !benchZeroCaptured
                || !Double.isFinite(benchAnalogAngle) || Math.abs(target - commanded) > 0.1) return false;
        config.servoZeroOffset = servoOffset = servoOffset + benchAnalogAngle - commanded;
        setTarget(0);
        return true;
    }

    private void requireBench() {
        if (!config.benchControlsEnabled || mode != Mode.TRACKING) {
            throw new IllegalStateException("Calibration controls require the standalone turret bench");
        }
    }

    public boolean isBenchEncoderTrimEnabled() { return !benchServoOnly && !servoOnlyFallback && benchZeroCaptured; }
    public boolean isBenchZeroCaptured() { return benchZeroCaptured; }
    public double getBenchAbsoluteOffset() { return config.absoluteOffset; }
    public double getAppliedDifferential() { return config.differential; }
    public double getBenchQuadratureAngle() { return benchZeroCaptured ? quadAngle(ticks) - quadratureOffset : Double.NaN; }
    public double getBenchAnalogAngle() { return benchAnalogAngle; }

    public void update(double now) {
        double dt = Math.max(0.0, now - previousTime);
        previousTime = now;
        if (state != State.READY || !outputsAllowed) {
            clearIntegral(); clearSettledAssist("NOT_READY"); angleAssist = 0; assistPreviousTarget = Double.NaN; integralState = "NOT_READY";
        }
        if (state == State.DISABLED) return;
        if (state == State.FAULT) {
            // Keep the alignment display live while the fault stays latched.
            if (mode == Mode.TRACKING) raw = readRaw();
            return;
        }
        if (!Double.isFinite(config.rateLimit) || config.rateLimit <= 0
                || !Double.isFinite(config.outerKp) || config.outerKp < 0
                || !Double.isFinite(config.settledAssistGain) || config.settledAssistGain < 0
                || !Double.isFinite(config.settledAssistMax) || config.settledAssistMax < 0
                || !Double.isFinite(config.settledAssistDeadband) || config.settledAssistDeadband < 0
                || !Double.isFinite(config.settledAssistDisagreement) || config.settledAssistDisagreement <= 0
                || !Double.isFinite(config.settledAssistDwellSeconds) || config.settledAssistDwellSeconds < 0
                || !Double.isFinite(config.negativeAngleAssistGain) || config.negativeAngleAssistGain < 0
                || !Double.isFinite(config.negativeAngleAssistMax) || config.negativeAngleAssistMax < 0
                || !Double.isFinite(config.outerKi) || config.outerKi < 0
                || !Double.isFinite(config.maxIntegralTrim) || config.maxIntegralTrim < 0
                || !Double.isFinite(config.integralResetTargetDelta) || config.integralResetTargetDelta <= 0
                || !Double.isFinite(config.integralPauseSeconds) || config.integralPauseSeconds < 0
                || !Double.isFinite(config.integralEncoderDisagreementDegrees) || config.integralEncoderDisagreementDegrees <= 0
                || !Double.isFinite(config.maxTrim) || config.maxTrim < 0
                || !Double.isFinite(config.fixedAngle)
                || !Double.isFinite(config.unreachableSwitchHysteresis) || config.unreachableSwitchHysteresis < 0) {
            fail("Invalid live turret control settings");
            return;
        }
        if (mode == Mode.TRACKING) {
            ticks = hardware.encoderTicks();
            int deltaTicks = ticks - previousTicks;
            previousTicks = ticks;
            velocity = dt > 1e-6 ? deltaTicks * config.quadSign / config.countsPerDegree() / dt : 0;
            raw = readRaw();
            if (config.benchControlsEnabled && benchZeroCaptured) {
                // Unwrap consecutive phases, independently of quadrature and the command.
                // A bad sample invalidates this diagnostic until another zero capture.
                benchAnalogAngle += config.absoluteSign * wrap180(raw - benchPreviousRaw) / config.encoderRatio;
                benchPreviousRaw = raw;
            }
            if (calibrated) measured = quadAngle(ticks) - quadratureOffset;
            if (!outputsAllowed && handoff != null) checkHandoff(now);
        }
        if (!outputsAllowed) {
            if (startRequested && !handoffPending) beginOutputs(now);
            cacheSnapshot();
            return;
        }

        if (state == State.CENTERING) {
            boolean stable = Math.abs(velocity) <= config.readySpeed && Double.isFinite(raw);
            if (Double.isFinite(raw)) {
                sampleCenterWindow(now);
            } else {
                clearCenterWindow();
            }
            // Keep the existing motion test independent from the analog-spread window.
            // A genuine sweep resets the analog window as its phase leaves the allowed spread.
            if (dt > 0.0) stableLoops = stable ? stableLoops + 1 : 0;
            if (now - centerStarted >= config.settleSeconds && stableLoops >= config.readyLoops
                    && centerAnalogSamples >= config.readyLoops
                    && centerStableElapsed >= config.startupAnalogStableSeconds) {
                double resolved = resolveAbsolute(centerRawAverage, config.centerAngle,
                        config.encoderRatio, config.absoluteSign, config.absoluteOffset,
                        config.minAngle, config.maxAngle);
                if (!Double.isFinite(resolved)
                        || Math.abs(resolved - config.centerAngle) > config.maxCenterError) {
                    calibrationFailed("Center angle disagrees with analog encoder; check phase/zero offset");
                    return;
                }
                quadratureOffset = quadAngle(ticks) - resolved;
                // This learns servo zero ONLY after an intentional known-position command.
                servoOffset = config.servoZeroOffset + resolved - config.centerAngle;
                measured = target = commanded = resolved;
                calibrationSummary = calibrationDetails("STARTUP_CENTER", centerRawAverage, resolved);
                calibrated = true;
                state = State.READY;
                status = "Calibrated from center; using quadrature";
                readyLoops = 0;
                if (autonomous) setTarget(config.autonomousAngle);
            } else if (now - centerStarted >= config.timeoutSeconds) {
                calibrationFailed("Calibration timed out; check encoder and turret motion");
            }
            cacheSnapshot();
            return;
        }

        if (mode == Mode.FIXED) {
            double fixed = clip(config.fixedAngle, config.minAngle, config.maxAngle);
            if (target != fixed) fixedStarted = now;
            setTarget(config.fixedAngle);
        }
        if (mode == Mode.TRACKING && !benchServoOnly && (!Double.isFinite(measured)
                || measured < config.minAngle - config.maxCenterError
                || measured > config.maxAngle + config.maxCenterError)) {
            if (config.encoderFallbackEnabled) {
                useServoOnly("quadrature outside travel");
            } else {
                fail("Quadrature position outside turret travel; recalibration required");
                return;
            }
        }
        if (mode == Mode.TRACKING && !benchServoOnly && config.encoderFallbackEnabled && !servoOnlyFallback) {
            // Compare phases modulo one encoder revolution. This does not choose a
            // potentially ambiguous analog branch (phase repeats every 200 turret degrees).
            double expectedPhase = expectedRawPhase(measured);
            double error = Math.abs(wrap180(raw - expectedPhase)) / config.encoderRatio;
            if (!Double.isFinite(error) || error > config.encoderDisagreementDegrees) {
                if (!Double.isFinite(disagreementStarted)) disagreementStarted = now;
                if (now - disagreementStarted >= config.encoderDisagreementSeconds) {
                    useServoOnly("encoder disagreement or invalid analog signal");
                }
            } else {
                disagreementStarted = Double.NaN;
            }
        }
        if (servoOnlyFallback) {
            // Raw counts and phase remain available for diagnosis; these are no
            // longer trustworthy measurements for trim or an on-target assertion.
            measured = velocity = Double.NaN;
        }
        double step = Math.max(0, config.rateLimit) * Math.min(dt, 0.1);
        double previousCommand = commanded;
        commanded += clip(target - commanded, -step, step);
        if (mode == Mode.FIXED && previousCommand != commanded) fixedStarted = now;
        boolean feedbackEnabled = mode == Mode.TRACKING && !benchServoOnly && !servoOnlyFallback;
        feedbackError = feedbackEnabled ? target - measured : Double.NaN;
        double targetRate = Double.isFinite(integralPreviousTarget) && dt > 0
                ? Math.abs(target - integralPreviousTarget) / dt : Double.POSITIVE_INFINITY;
        integralPreviousTarget = target;
        double assistTargetRate = Double.isFinite(assistPreviousTarget) && dt > 0
                ? Math.abs(target - assistPreviousTarget) / dt : Double.POSITIVE_INFINITY;
        assistPreviousTarget = target;
        updateSettledAssist(now, dt, feedbackEnabled, assistTargetRate);
        boolean assistTrusted = !config.settledAssistEnabled && feedbackEnabled && angleAssistAllowed && config.negativeAngleAssistEnabled
                && targetReachable && integralMotionAllowed && dt > 0 && dt <= .15
                && getEncoderDisagreementDegrees() <= config.integralEncoderDisagreementDegrees
                && assistTargetRate <= 3 && Math.abs(target - commanded) <= .1 && Math.abs(velocity) <= 10;
        // Fade in between -45 and -75 degrees. Unlike a fixed aim offset, this cannot
        // push farther in the wrong direction when a new session has opposite error.
        double assistWeight = clip((-target - 45) / 30, 0, 1);
        double desiredAssist = assistTrusted ? assistWeight * clip(config.negativeAngleAssistGain
                * Math.min(0, feedbackError + 1), -config.negativeAngleAssistMax, 0) : 0;
        if (!assistTrusted) angleAssist = 0;
        else angleAssist += clip(desiredAssist - angleAssist, -2 * dt, 2 * dt);
        String reset = !feedbackEnabled ? "FEEDBACK_UNAVAILABLE" : config.outerKi <= 0 ? "DISABLED"
                : !targetReachable ? "UNREACHABLE" : !(dt > 0 && dt <= .15) ? "CONTROL_SAMPLE_GAP"
                : !(getEncoderDisagreementDegrees() <= config.integralEncoderDisagreementDegrees) ? "ENCODER_DISAGREEMENT" : "";
        String pause = !integralMotionAllowed ? "CHASSIS_MOTION" : targetRate > 3 ? "TARGET_MOVING"
                : Math.abs(target - commanded) > .1 ? "COMMAND_MOVING"
                : Math.abs(velocity) > 10 ? "TURRET_MOVING" : "";
        if (!reset.isEmpty()) {
            clearIntegral(reset); integralState = "RESET_" + reset;
        } else if (!pause.isEmpty()) {
            if (!Double.isFinite(integralPauseStarted)) integralPauseStarted = now;
            if (now - integralPauseStarted >= config.integralPauseSeconds) {
                clearIntegral("SUSTAINED_" + pause);
                integralState = "RESET_SUSTAINED_" + pause;
            } else integralState = "PAUSED_" + pause;
        } else {
            integralPauseStarted = Double.NaN;
            integralState = "ACCUMULATING";
            double candidate = clip(integralTrim + config.outerKi * feedbackError * dt,
                    -config.maxIntegralTrim, config.maxIntegralTrim);
            double proposed = config.outerKp * feedbackError + candidate + angleAssist + settledAssist;
            double bounded = clip(commanded + clip(proposed, -config.maxTrim, config.maxTrim),
                    config.minAngle, config.maxAngle) - commanded;
            // Accept unwinding, but do not integrate farther into a trim/travel limit.
            if (Math.abs(proposed - bounded) <= 1e-9 || feedbackError * (proposed - bounded) <= 0)
                integralTrim = candidate;
            else integralState = "PAUSED_OUTPUT_LIMIT";
        }
        boolean smoothing = feedbackEnabled && config.feedbackSmoothingEnabled && !autonomous
                && config.feedbackSmoothingValid();
        if (smoothing && dt > 0 && dt <= .15) {
            double alpha = dt / (config.feedbackVelocityFilterSeconds + dt);
            filteredFeedbackVelocity += alpha * (velocity - filteredFeedbackVelocity);
            // Damping is for a settled bearing; do not resist an intentional tracking sweep.
            feedbackDamping = assistTargetRate <= 3 && Math.abs(target-commanded) <= .1
                    ? clip(-config.feedbackKd * filteredFeedbackVelocity,
                        -config.feedbackDampingMax, config.feedbackDampingMax) : 0;
        } else {
            filteredFeedbackVelocity = feedbackDamping = 0;
        }
        double requestedTrim = feedbackEnabled ? config.outerKp * feedbackError + integralTrim
                + angleAssist + settledAssist + feedbackDamping : 0;
        lastIntegralTrim = feedbackEnabled ? integralTrim : 0;
        double trim = clip(requestedTrim, -config.maxTrim, config.maxTrim);
        if (smoothing) {
            double trimStep = config.feedbackTrimRate * Math.max(0, Math.min(dt, .1));
            trim = clip(trim, appliedFeedbackTrim-trimStep, appliedFeedbackTrim+trimStep);
            trim = clip(trim, -config.maxTrim, config.maxTrim);
        }
        double outputAngle = clip(commanded + trim, config.minAngle, config.maxAngle);
        appliedFeedbackTrim = outputAngle - commanded;
        feedbackTrimLimited = Math.abs(appliedFeedbackTrim - requestedTrim) > 1e-9;
        apply(outputAngle);
        readyLoops = mode == Mode.TRACKING && targetReachable
                && Math.abs(target - measured) <= config.readyTolerance
                && Math.abs(velocity) <= config.readySpeed ? readyLoops + 1 : 0;
        cacheSnapshot();
    }

    public double getFeedbackDampingDegrees() { return feedbackDamping; }

    /** Bounded proportional help only in the direction independently supported by both encoders. */
    private void updateSettledAssist(double now, double dt, boolean feedbackEnabled, double targetRate) {
        settledCommonError = Double.NaN;
        String blocked = !config.settledAssistEnabled || !angleAssistAllowed ? "DISABLED"
                : !feedbackEnabled ? "FEEDBACK_UNAVAILABLE" : !targetReachable ? "UNREACHABLE"
                : !(dt > 0 && dt <= .15) ? "CONTROL_SAMPLE_GAP"
                : !integralMotionAllowed ? "CHASSIS_MOTION"
                : targetRate > 3 ? "TARGET_MOVING" : Math.abs(target-commanded) > .1 ? "COMMAND_MOVING"
                : Math.abs(velocity) > 10 ? "TURRET_MOVING" : "";
        if (!blocked.isEmpty()) { clearSettledAssist(blocked); return; }
        double disagreement = getSignedEncoderDisagreementDegrees();
        // This helper does not integrate or change the trusted reference. It may help
        // across the 2deg integral cutoff only when both sensors still agree on direction.
        if (!Double.isFinite(disagreement) || Math.abs(disagreement) > config.settledAssistDisagreement
                || Math.abs(disagreement) > config.encoderDisagreementDegrees) {
            clearSettledAssist("ENCODER_DISAGREEMENT"); return;
        }
        double analogError = feedbackError - disagreement;
        if (!Double.isFinite(feedbackError) || !Double.isFinite(analogError)) {
            clearSettledAssist("INVALID_ERROR"); return;
        }
        if (feedbackError * analogError <= 0) {
            clearSettledAssist("ENCODER_DIRECTION_CONFLICT"); return;
        }
        settledCommonError = Math.copySign(Math.min(Math.abs(feedbackError),Math.abs(analogError)),feedbackError);
        if (Math.abs(settledCommonError) <= config.settledAssistDeadband) {
            // No accumulation or minimum correction inside the measured error band.
            settledAssist += clip(-settledAssist,-2*dt,2*dt);
            settledAssistSince = Double.NaN; settledAssistState = "WITHIN_BAND"; return;
        }
        if (!Double.isFinite(settledAssistSince)) settledAssistSince = now;
        if (now-settledAssistSince < config.settledAssistDwellSeconds) {
            settledAssistState = "SETTLING"; return;
        }
        double requested = clip(config.settledAssistGain * Math.copySign(
                Math.abs(settledCommonError)-config.settledAssistDeadband,settledCommonError),
                -config.settledAssistMax,config.settledAssistMax);
        settledAssist += clip(requested-settledAssist,-2*dt,2*dt);
        settledAssistState = "CORRECTING";
    }

    private void clearSettledAssist(String reason) {
        settledAssist=0; settledAssistSince=Double.NaN; settledAssistState=reason;
    }

    private void clearCenterWindow() {
        centerSamples.clear();
        centerRawAnchor = centerRawAverage = centerStableSince = centerLastSample = Double.NaN;
        centerMinDelta = centerMaxDelta = centerStableElapsed = 0.0;
        stableLoops = centerAnalogSamples = 0;
    }

    private void sampleCenterWindow(double now) {
        if (Double.isFinite(centerLastSample) && now <= centerLastSample) return;
        // A long loop pause cannot count as continuous observation of a stable angle.
        if (Double.isFinite(centerLastSample)
                && now - centerLastSample > Math.max(0.25, 2 * config.startupAnalogStableSeconds))
            centerSamples.clear();
        centerSamples.addLast(new PhaseSample(now, raw));
        double cutoff = now - config.startupAnalogStableSeconds;
        while (centerSamples.size() > 1) {
            PhaseSample oldest = centerSamples.removeFirst();
            if (centerSamples.peekFirst().time > cutoff) {
                centerSamples.addFirst(oldest); // Keep one boundary sample to prove the full duration.
                break;
            }
        }
        centerRawAnchor = centerSamples.peekFirst().phase;
        centerMinDelta = centerMaxDelta = 0;
        double totalDelta = 0;
        for (PhaseSample sample : centerSamples) {
            double delta = wrap180(sample.phase - centerRawAnchor) / config.encoderRatio;
            centerMinDelta = Math.min(centerMinDelta, delta);
            centerMaxDelta = Math.max(centerMaxDelta, delta);
            totalDelta += delta;
        }
        if (centerMaxDelta - centerMinDelta > config.startupAnalogTolerance) {
            // Exclude a spike from both the zero estimate and the next validation window.
            centerSamples.clear();
            centerSamples.addLast(new PhaseSample(now, raw));
            centerRawAnchor = raw;
            centerMinDelta = centerMaxDelta = totalDelta = 0;
        }
        centerAnalogSamples = centerSamples.size();
        centerRawAverage = wrap360(centerRawAnchor + totalDelta / centerAnalogSamples * config.encoderRatio);
        centerStableSince = centerSamples.peekFirst().time;
        centerLastSample = now;
        centerStableElapsed = Math.max(0.0, now - centerStableSince);
    }

    private void checkHandoff(double now) {
        if (Double.isFinite(handoffLastSample) && now <= handoffLastSample) return;
        handoffLastSample = now;
        handoffCheckError = handoffPhaseError(handoff);
        if (matches(handoff)) {
            handoffBadSince = Double.NaN;
            handoffBadSamples = 0;
            if (!Double.isFinite(handoffGoodSince)) handoffGoodSince = now;
            handoffGoodSamples++;
            if (handoffGoodSamples >= config.readyLoops && now - handoffGoodSince >= config.handoffConfirmSeconds) {
                quadratureOffset = handoff.quadratureOffset;
                servoOffset = handoff.servoOffset;
                measured = quadAngle(ticks) - quadratureOffset;
                target = commanded = measured;
                leftPosition = handoff.leftPosition;
                rightPosition = handoff.rightPosition;
                calibrated = restoredFromAutonomous = true;
                calibrationSummary = calibrationDetails("AUTONOMOUS_HANDOFF", raw, measured);
                handoffPending = false;
                status = "Autonomous reference confirmed; outputs blocked until Play";
            }
        } else {
            if (!handoffPending) handoffCheckStarted = now;
            handoffPending = true;
            handoffGoodSince = Double.NaN;
            handoffGoodSamples = 0;
            if (!Double.isFinite(handoffBadSince)) handoffBadSince = now;
            handoffBadSamples++;
            if (handoffBadSamples >= config.readyLoops && now - handoffBadSince >= config.handoffConfirmSeconds) {
                rejectHandoff("Encoder reference disagrees consistently; calibration will run after Play");
                return;
            }
        }
        if (handoffPending) {
            status = "Verifying autonomous encoder reference; outputs blocked";
            if (now - handoffCheckStarted >= config.timeoutSeconds)
                rejectHandoff("Encoder reference validation timed out; calibration will run after Play");
        }
    }

    private void rejectHandoff(String reason) {
        calibrated = restoredFromAutonomous = handoffPending = false;
        measured = Double.NaN;
        handoff = null;
        status = reason;
    }

    private void useServoOnly(String reason) {
        clearIntegral("ENCODER_FALLBACK");
        if (servoOnlyFallback) return;
        servoOnlyFallback = true;
        if (config.benchControlsEnabled) benchServoOnly = true;
        readyLoops = 0;
        status = "SERVO_ONLY fallback: " + reason + "; encoder trim disabled until re-Init";
    }

    private void calibrationFailed(String reason) {
        if (config.allowStartupServoFallback) {
            state = State.READY;
            servoOffset = config.servoZeroOffset;
            measured = velocity = Double.NaN;
            useServoOnly(reason);
        } else {
            fail(reason);
        }
    }

    public boolean isServoOnlyFallback() { return servoOnlyFallback; }

    public void setTarget(double angle) {
        if (!Double.isFinite(angle)) return;
        if (Math.abs(angle - target) >= config.integralResetTargetDelta) clearIntegral("TARGET_JUMP");
        target = clip(angle, config.minAngle, config.maxAngle);
        targetReachable = target == angle;
    }

    /** Aim using the chassis pose, while leaving all chassis stick inputs untouched. */
    public void aim(double fieldBearingDegrees, double robotHeadingDegrees) {
        if (mode != Mode.TRACKING || (!calibrated && !servoOnlyFallback && !benchServoOnly)
                || !outputsAllowed || state != State.READY
                || !Double.isFinite(fieldBearingDegrees) || !Double.isFinite(robotHeadingDegrees)) return;
        double base = config.robotRelativeSign * wrap180(fieldBearingDegrees - robotHeadingDegrees)
                + config.frontOffset;
        double candidate = nearestEquivalent(base, target, config.minAngle, config.maxAngle, 360);
        if (Double.isFinite(candidate)) {
            setTarget(candidate);
        } else {
            // Prefer the endpoint nearest the previous target until the other is clearly better.
            // Tiny bearing changes at the back of the blind arc must not request a full sweep.
            double preferred = Math.abs(target - config.minAngle) <= Math.abs(target - config.maxAngle)
                    ? config.minAngle : config.maxAngle;
            double other = preferred == config.minAngle ? config.maxAngle : config.minAngle;
            double preferredError = Math.abs(wrap180(base - preferred));
            double otherError = Math.abs(wrap180(base - other));
            target = otherError + config.unreachableSwitchHysteresis < preferredError ? other : preferred;
            targetReachable = false;
        }
    }

    /** Geometry-only query: never changes target, readiness, sensors or servo outputs. */
    public boolean isBearingReachable(double fieldBearingDegrees, double robotHeadingDegrees) {
        if (!Double.isFinite(fieldBearingDegrees) || !Double.isFinite(robotHeadingDegrees)) return false;
        double base = config.robotRelativeSign * wrap180(fieldBearingDegrees - robotHeadingDegrees)
                + config.frontOffset;
        return Double.isFinite(nearestEquivalent(base, target, config.minAngle, config.maxAngle, 360));
    }

    /** Geometry only: smallest practical chassis turn that brings the goal inside turret travel. */
    public double nearestReachableChassisHeading(double fieldBearingDegrees, double robotHeadingDegrees,
                                                 double marginDegrees) {
        if (!Double.isFinite(marginDegrees) || marginDegrees < 0
                || 2 * marginDegrees >= config.maxAngle - config.minAngle)
            throw new IllegalArgumentException("Turret chassis-assist margin must leave a nonempty travel interval");
        if (!Double.isFinite(fieldBearingDegrees) || !Double.isFinite(robotHeadingDegrees)) return Double.NaN;
        double min = config.minAngle + marginDegrees, max = config.maxAngle - marginDegrees;
        double base = config.robotRelativeSign * wrap180(fieldBearingDegrees - robotHeadingDegrees)
                + config.frontOffset;
        if (Double.isFinite(nearestEquivalent(base, target, min, max, 360))) return robotHeadingDegrees;
        double preferred = Math.abs(target - min) <= Math.abs(target - max) ? min : max;
        double other = preferred == min ? max : min;
        double preferredTurn = config.robotRelativeSign * wrap180(base - preferred);
        double otherTurn = config.robotRelativeSign * wrap180(base - other);
        // Match endpoint continuity: tiny noise at the blind-arc midpoint must not reverse the turn.
        double turn = Math.abs(otherTurn) + config.unreachableSwitchHysteresis < Math.abs(preferredTurn)
                ? otherTurn : preferredTurn;
        return wrap180(robotHeadingDegrees + turn);
    }

    /**
     * Last coherent active-loop sample. Never read hardware here: Stop can return dummy zeros.
     * Continuous quadrature counts still account for motion after this sample during TeleOp restore.
     */
    public Snapshot snapshot() {
        if (config.benchControlsEnabled || mode != Mode.TRACKING || !calibrated
                || state != State.READY || servoOnlyFallback) return null;
        return lastGoodSnapshot;
    }

    private void cacheSnapshot() {
        if (config.benchControlsEnabled || mode != Mode.TRACKING || !calibrated
                || state != State.READY || servoOnlyFallback) return;
        double angle = quadAngle(ticks) - quadratureOffset;
        double phaseError = Math.abs(wrap180(raw - expectedRawPhase(angle))) / config.encoderRatio;
        // Count zero and analog phase zero can each be legitimate. Validate their relationship,
        // rather than banning either value; the shutdown pair in the Dec 4 log fails this check.
        if (!Double.isFinite(angle) || !Double.isFinite(phaseError)
                || phaseError > config.handoffTolerance
                || angle < config.minAngle || angle > config.maxAngle
                || !Double.isFinite(leftPosition) || !Double.isFinite(rightPosition)) return;
        lastGoodSnapshot = new Snapshot(config.calibrationKey(), ticks, angle, quadratureOffset,
                servoOffset, raw, leftPosition, rightPosition);
    }

    public void stop() { clearSettledAssist("STOP"); angleAssist = 0; angleAssistAllowed = false; outputsAllowed = startRequested = false; readyLoops = 0; integralMotionAllowed = false; clearIntegral("STOP"); }
    public void fail(String reason) {
        integralMotionAllowed = false; clearIntegral("FAULT");
        state = State.FAULT;
        calibrated = outputsAllowed = startRequested = false;
        status = reason;
    }

    private boolean matches(Snapshot reference) {
        double angle = quadAngle(ticks) - reference.quadratureOffset;
        double phaseError = handoffPhaseError(reference);
        return Double.isFinite(angle) && Double.isFinite(phaseError)
                && angle >= config.minAngle && angle <= config.maxAngle
                && phaseError <= config.handoffTolerance;
    }

    private double handoffPhaseError(Snapshot reference) {
        double movement = (ticks - reference.encoderTicks) * config.quadSign / config.countsPerDegree();
        double expectedPhaseChange = movement * config.encoderRatio / config.absoluteSign;
        return Math.abs(wrap180(raw - reference.absoluteRaw - expectedPhaseChange)) / config.encoderRatio;
    }

    private double quadAngle(int count) { return count * config.quadSign / config.countsPerDegree(); }
    private double expectedRawPhase(double turretAngle) {
        return wrap360((turretAngle - config.absoluteOffset) * config.encoderRatio / config.absoluteSign);
    }
    private double readRaw() {
        double voltage = hardware.absoluteVoltage();
        rawVoltage = voltage;
        return !Double.isFinite(voltage) || voltage < 0 || voltage > config.absoluteMaxVoltage + 0.1
                ? Double.NaN : wrap360(voltage / config.absoluteMaxVoltage * 360);
    }

    private void apply(double angle) {
        if (!outputsAllowed) return;
        double half = config.differential / 2;
        leftPosition = position(clip(angle + half, config.minAngle, config.maxAngle));
        rightPosition = position(clip(angle - half, config.minAngle, config.maxAngle));
        hardware.writeServos(leftPosition, rightPosition);
    }

    private double position(double angle) {
        return clip(config.servoCenter - (angle - servoOffset) / config.servoTravel,
                config.minServo, config.maxServo);
    }

    public Mode getMode() { return mode; }
    public State getState() { return state; }
    public String getStatus() { return status; }
    public boolean isCalibrated() { return calibrated; }
    public boolean isRestoredFromAutonomous() { return restoredFromAutonomous; }
    public boolean canShoot(double now) {
        return mode == Mode.CHASSIS_ONLY || (outputsAllowed && state == State.READY
                && (mode != Mode.FIXED || now - fixedStarted >= config.settleSeconds));
    }
    public boolean isAimReady() { return readyLoops >= config.readyLoops; }
    public boolean isTargetReachable() { return targetReachable; }
    public double getMeasuredAngle() { return measured; }
    public int getCachedEncoderTicks() { return ticks; }
    public double getCommandedAngle() { return commanded; }
    public double getVelocity() { return velocity; }
    public double getTarget() { return target; }
    public double getRawDegrees() { return raw; }
    /** Cached samples/commands only: logging must not add hardware reads. */
    public double getRawVoltage() { return rawVoltage; }
    public void setAngleAssistAllowed(boolean allowed) {
        angleAssistAllowed = allowed;
        if (!allowed) { angleAssist = 0; clearSettledAssist("DISABLED"); }
    }
    public double getSettledAssistDegrees() { return settledAssist; }
    public double getSettledCommonErrorDegrees() { return settledCommonError; }
    public String getSettledAssistState() { return settledAssistState; }
    /** Extra requested correction; total applied trim remains bounded by maxTrim/travel. */
    public double getAngleAssistDegrees() { return angleAssist; }
    public double getAppliedFeedbackTrimDegrees() { return appliedFeedbackTrim; }
    /** Error used by the last control update, before a later OpMode target request. */
    public double getFeedbackErrorDegrees() { return feedbackError; }
    public double getIntegralTrimDegrees() { return lastIntegralTrim; }
    public void setIntegralMotionAllowed(boolean allowed) {
        integralMotionAllowed = allowed;
    }
    private void clearIntegral() { clearIntegral("CALIBRATION_OR_STATE"); }
    private void clearIntegral(String reason) {
        if (Math.abs(integralTrim) > 1e-9) { integralResetCount++; integralResetReason = reason; }
        integralTrim = 0; integralPreviousTarget = Double.NaN; integralPauseStarted = Double.NaN;
    }
    public String getIntegralState() { return integralState; }
    public String getIntegralResetReason() { return integralResetReason; }
    public int getIntegralResetCount() { return integralResetCount; }
    public String getCalibrationSummary() { return calibrationSummary; }
    private String calibrationDetails(String source, double phase, double resolved) {
        return "source=" + source + (source.equals("STARTUP_CENTER") ? " settled_analog_phase_deg=" : " analog_phase_deg=") + phase
                + (source.equals("STARTUP_CENTER") ? " resolved_center_deg=" : " restored_angle_deg=") + resolved + " quad_ticks=" + ticks
                + " quad_reference_deg=" + quadratureOffset + " learned_servo_zero_deg=" + servoOffset;
    }
    /** Includes the trim cap and the final travel-angle clamp. */
    public boolean isFeedbackTrimLimited() { return feedbackTrimLimited; }
    public double getEncoderDisagreementDegrees() {
        return Math.abs(getSignedEncoderDisagreementDegrees());
    }
    /** Signed analog-minus-quadrature difference in turret degrees, from cached readings. */
    public double getSignedEncoderDisagreementDegrees() {
        return mode == Mode.TRACKING && calibrated && !servoOnlyFallback && Double.isFinite(measured)
                ? config.absoluteSign * wrap180(raw - expectedRawPhase(measured)) / config.encoderRatio : Double.NaN;
    }
    public double getExpectedCenterPhase() { return expectedRawPhase(config.centerAngle); }
    public double getServoOffset() { return servoOffset; }
    public double getStartupAnalogStableSeconds() { return centerStableElapsed; }
    public double getStartupAnalogSpreadDegrees() { return centerMaxDelta - centerMinDelta; }
    public boolean isHandoffPending() { return handoffPending; }
    public double getHandoffCheckErrorDegrees() { return handoffCheckError; }
    public double getLeftPosition() { return leftPosition; }
    public double getRightPosition() { return rightPosition; }
    public double getFixedRobotRelativeHeading() {
        return (clip(config.fixedAngle, config.minAngle, config.maxAngle) - config.frontOffset)
                / config.robotRelativeSign;
    }

    public static double resolveAbsolute(double raw, double expected, double ratio, double sign,
                                         double offset, double min, double max) {
        return nearestEquivalent(sign * raw / ratio + offset, expected, min, max, 360 / ratio);
    }

    private static double nearestEquivalent(double base, double reference,
                                            double min, double max, double period) {
        if (!Double.isFinite(base) || !(period > 0)) return Double.NaN;
        double first = Math.ceil((min - base) / period);
        double last = Math.floor((max - base) / period);
        if (first > last) return Double.NaN;
        double sector = clip(Math.rint((reference - base) / period), first, last);
        return base + sector * period;
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
    private static double wrap360(double value) { return (value % 360 + 360) % 360; }
    private static double wrap180(double value) { return wrap360(value + 180) - 180; }
}

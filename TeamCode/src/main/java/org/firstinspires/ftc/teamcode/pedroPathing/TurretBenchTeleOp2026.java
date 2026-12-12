package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem2026;
import org.firstinspires.ftc.teamcode.util.TurretController2026;

/** Standalone turret fixture. Its field position is fixed and only the Pinpoint yaw is used. */
@TeleOp(name = "Turret Bench 2026", group = "Test")
public final class TurretBenchTeleOp2026 extends OpMode {
    private static final double[] SWEEP_SPEEDS_DEG_PER_SECOND = {15, 30, 60, 90, 120, 180, 270, 360};
    private static final double STICK_DEADBAND = 0.1;
    private GoBildaPinpointDriver pinpoint;
    private List<LynxModule> hubs;
    private TurretSubsystem2026 turret;
    private Pose startPose;
    private DeviceStatus status;
    private double fieldHeading;
    private double chassisYawDegreesPerSecond = Double.NaN;
    private boolean stationaryFeedbackAllowed;
    private boolean manual = true;
    private int speedIndex = 2;
    private long lastLoopNanos;
    private double differential, servoZeroOffset;
    private String calibrationMessage = "During Init: align physical zero by hand, then press B.";

    @Override public void init() {
        startPose = Pickles2026Teleop.configuredStartingPose();
        if (!Double.isFinite(startPose.getX()) || !Double.isFinite(startPose.getY())
                || !Double.isFinite(startPose.getHeading())) {
            throw new IllegalArgumentException("Minimal TeleOp start pose must be finite");
        }
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        turret = TurretSubsystem2026.createBenchTurret(hardwareMap);
        differential = TurretSubsystem2026.SERVO_DIFFERENTIAL_DEGREES;
        servoZeroOffset = TurretSubsystem2026.SERVO_ZERO_OFFSET_DEGREES;
        turret.setBenchTuning(differential, servoZeroOffset);
        hubs = hardwareMap.getAll(LynxModule.class);
        // Calibrate at the fixture's physical starting orientation. Add the field heading in software.
        pinpoint.resetPosAndIMU();
    }

    private void readSensors() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        pinpoint.update();
        status = pinpoint.getDeviceStatus();
        fieldHeading = Double.NaN;
        chassisYawDegreesPerSecond = Double.NaN;
        // A missing pod affects translation. An IMU fault or a bad I2C sample can affect yaw.
        if (status == DeviceStatus.READY || status == DeviceStatus.FAULT_NO_PODS_DETECTED
                || status == DeviceStatus.FAULT_X_POD_NOT_DETECTED || status == DeviceStatus.FAULT_Y_POD_NOT_DETECTED) {
            fieldHeading = AngleUnit.normalizeRadians(startPose.getHeading() + pinpoint.getHeading(AngleUnit.RADIANS));
            chassisYawDegreesPerSecond = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        }
    }

    @Override public void init_loop() {
        readSensors();
        turret.periodic(); // Passive encoder readings until startBench().
        if (gamepad1.bWasPressed()) {
            calibrationMessage = turret.captureBenchZero()
                    ? "Encoder zero captured. After Play, adjust servo zero if needed."
                    : "Zero not captured: check analog phase is valid.";
        }
        telemetry.addLine("Init: align the turret to physical zero by hand, then B captures encoder zero.");
        telemetry.addLine("Play starts MANUAL / SERVO ONLY at the configured servo center.");
        showTelemetry(Pickles2026Teleop.calculateShotSettings(startPose));
    }

    @Override public void start() {
        manual = true;
        lastLoopNanos = System.nanoTime();
        turret.startBench();
    }

    @Override public void loop() {
        readSensors();
        long now = System.nanoTime();
        double dt = Math.min(0.1, Math.max(0, (now - lastLoopNanos) / 1e9));
        lastLoopNanos = now;
        Pickles2026Teleop.ShotSettings shot = Pickles2026Teleop.calculateShotSettings(startPose);
        TurretController2026 controller = turret.getLoggingController();
        if (gamepad1.dpadUpWasPressed()) speedIndex = Math.min(speedIndex + 1, SWEEP_SPEEDS_DEG_PER_SECOND.length - 1);
        if (gamepad1.dpadDownWasPressed()) speedIndex = Math.max(speedIndex - 1, 0);
        if (gamepad1.leftBumperWasPressed()) differential -= 0.5;
        if (gamepad1.rightBumperWasPressed()) differential += 0.5;
        if (gamepad1.dpadLeftWasPressed()) servoZeroOffset -= 0.5;
        if (gamepad1.dpadRightWasPressed()) servoZeroOffset += 0.5;
        turret.setBenchTuning(differential, servoZeroOffset);
        if (gamepad1.xWasPressed()) {
            boolean enable = !controller.isBenchEncoderTrimEnabled();
            calibrationMessage = turret.setBenchEncoderTrim(enable)
                    ? (enable ? "Encoder trim ON." : "Encoder trim OFF; servo only.")
                    : "Capture zero with B before enabling encoder trim (recapture after a fallback).";
        }
        if (gamepad1.aWasPressed()) {
            manual = !manual;
            if (manual && turret.canShoot()) turret.holdCommandedAngle();
        }
        if (gamepad1.yWasPressed()) {
            manual = true;
            controller.setTarget(0);
        }
        if (manual) {
            if (turret.canShoot()) adjustManualTarget(dt);
        } else if (Double.isFinite(fieldHeading)) {
            turret.aimAt(shot.aimX, shot.aimY, startPose.getX(), startPose.getY(), fieldHeading);
        }
        stationaryFeedbackAllowed = updateBenchFeedback(controller, manual, gamepad1.right_stick_x,
                fieldHeading, chassisYawDegreesPerSecond);
        turret.periodic();
        if (gamepad1.startWasPressed()) {
            if (manual && Math.abs(gamepad1.right_stick_x) <= STICK_DEADBAND && turret.learnBenchServoZero()) {
                servoZeroOffset = controller.getServoOffset();
                calibrationMessage = "Servo zero learned from analog; returning to physical zero.";
            } else {
                calibrationMessage = "Servo zero: capture encoder zero first, use MANUAL / trim OFF, and let the turret settle.";
            }
        }
        if (gamepad1.bWasPressed()) {
            if (!manual || Math.abs(gamepad1.right_stick_x) > STICK_DEADBAND
                    || controller.isBenchEncoderTrimEnabled()) {
                calibrationMessage = "Capture: use MANUAL with trim OFF, align physical zero, release the stick, press B.";
            } else if (turret.captureBenchZero()) {
                servoZeroOffset = controller.getServoOffset();
                calibrationMessage = "Zero captured. Copy the values below after verifying the sweep.";
            } else {
                calibrationMessage = "Zero not captured: command must settle away from travel limits; analog phase must be valid.";
            }
        }
        showTelemetry(shot);
    }

    private void adjustManualTarget(double dt) {
        double stick = gamepad1.right_stick_x;
        if (Math.abs(stick) <= STICK_DEADBAND) return;
        double input = Math.copySign((Math.abs(stick) - STICK_DEADBAND) / (1 - STICK_DEADBAND), stick);
        turret.stepTarget(input * SWEEP_SPEEDS_DEG_PER_SECOND[speedIndex] * dt);
    }

    /** Manual bench assumes a fixed chassis; yaw guards do not detect sideways hand movement. */
    static boolean updateBenchFeedback(TurretController2026 controller, boolean manual, double stick,
                                       double heading, double yawDegreesPerSecond) {
        boolean allowed = manual && controller.isBenchEncoderTrimEnabled()
                && Double.isFinite(stick) && Math.abs(stick) <= STICK_DEADBAND
                && Double.isFinite(heading) && Double.isFinite(yawDegreesPerSecond)
                && Math.abs(yawDegreesPerSecond) <= 3.0;
        controller.setIntegralMotionAllowed(allowed);
        controller.setAngleAssistAllowed(allowed);
        return allowed;
    }

    private void showTelemetry(Pickles2026Teleop.ShotSettings shot) {
        TurretController2026 controller = turret.getLoggingController();
        telemetry.addData("Bench control", manual ? "MANUAL" : "TRACKING");
        telemetry.addData("Bench encoder trim", controller.isBenchEncoderTrimEnabled() ? "ON" : "OFF / SERVO ONLY");
        telemetry.addData("Stationary full feedback", stationaryFeedbackAllowed ? "ALLOWED / KEEP CHASSIS STILL" : "BLOCKED");
        telemetry.addData("Feedback error / total trim", "%.2f / %.2f deg",
                controller.getFeedbackErrorDegrees(), controller.getAppliedFeedbackTrimDegrees());
        telemetry.addData("Integral trim / state", "%.2f deg / %s",
                controller.getIntegralTrimDegrees(), controller.getIntegralState());
        telemetry.addData("Settled assist / state", "%.2f deg / %s",
                controller.getSettledAssistDegrees(), controller.getSettledAssistState());
        telemetry.addData("Chassis yaw rate", "%.2f deg/s", chassisYawDegreesPerSecond);
        telemetry.addData("Turret status", controller.getStatus());
        telemetry.addData("Bench calibration", calibrationMessage);
        telemetry.addData("Analog phase / expected at zero", "%.2f / %.2f deg",
                controller.getRawDegrees(), controller.getExpectedCenterPhase());
        telemetry.addData("Quadrature ticks", controller.getCachedEncoderTicks());
        telemetry.addData("Physical zero captured", controller.isBenchZeroCaptured());
        telemetry.addData("Applied SERVO_DIFFERENTIAL_DEGREES", "%.2f", controller.getAppliedDifferential());
        telemetry.addData("Copy SERVO_ZERO_OFFSET_DEGREES", "%.3f", controller.getServoOffset());
        if (controller.isBenchZeroCaptured()) {
            telemetry.addData("Copy ABSOLUTE_TURRET_OFFSET_DEGREES", "%.4f", controller.getBenchAbsoluteOffset());
            telemetry.addData("Quadrature / analog from captured zero", "%.2f / %.2f deg",
                    controller.getBenchQuadratureAngle(), controller.getBenchAnalogAngle());
            telemetry.addData("Quadrature minus analog", "%.2f deg",
                    controller.getBenchQuadratureAngle() - controller.getBenchAnalogAngle());
            if (!controller.isBenchEncoderTrimEnabled()) {
                telemetry.addData("Estimated servo zero from analog (when settled)", "%.3f deg",
                        controller.getServoOffset() + controller.getBenchAnalogAngle() - controller.getCommandedAngle());
            }
        }
        telemetry.addData("Servo commanded angle", "%.2f deg", controller.getCommandedAngle());
        telemetry.addData("Servo L / R", "%.4f / %.4f", controller.getLeftPosition(), controller.getRightPosition());
        telemetry.addData("Configured encoder ratio / quad sign / analog sign", "%.4f / %.0f / %.0f",
                TurretSubsystem2026.ENCODER_TO_TURRET_RATIO, TurretSubsystem2026.QUAD_DIRECTION_SIGN,
                TurretSubsystem2026.ABSOLUTE_DIRECTION_SIGN);
        telemetry.addData("Pinpoint status", status);
        telemetry.addData("Fixed X / Y (in)", "%.2f / %.2f", startPose.getX(), startPose.getY());
        telemetry.addData("Field heading (deg)", Math.toDegrees(fieldHeading));
        telemetry.addData("Hive X / Y (in)", "%.2f / %.2f", shot.aimX, shot.aimY);
        telemetry.addData("Manual sweep speed (deg/s)", SWEEP_SPEEDS_DEG_PER_SECOND[speedIndex]);
        telemetry.addLine("GP1: A manual/tracking | stick sweeps | Y returns to zero | B captures physical zero | X trim on/off");
        telemetry.addLine("D-pad up/down: speed | left/right: servo zero +/-0.5 deg | LB/RB: differential +/-0.5 deg");
        telemetry.addLine("Start: learn servo zero from the settled analog angle and return to zero.");
        telemetry.addLine("Bench adjustments are session-only. Copy verified values to TurretSubsystem2026.");
    }

    @Override public void stop() {
        // SDK may call stop after an interrupted Init, before a controller was constructed.
        if (turret != null) turret.stop();
    }
}

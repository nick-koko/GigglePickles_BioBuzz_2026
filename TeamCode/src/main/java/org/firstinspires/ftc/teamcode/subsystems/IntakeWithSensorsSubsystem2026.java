package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.core.commands.Command;
import dev.nextftc.ftc.ActiveOpMode;

/**
 * 2026 intake, middle-transfer, and shooter-feeder subsystem.
 *
 * <p>Four break beams represent the four final ball positions, ordered from
 * the shooter back toward the intake entrance. Position detections latch so a
 * hole in a ball cannot make the count decrease. Starting a shooting feed
 * clears all four tracked positions. Sustained top-down blocked-beam stacks
 * reconcile missed edges, without repeatedly counting a blocked sensor.</p>
 */
@Configurable
public class IntakeWithSensorsSubsystem2026 implements Subsystem {

    public static final IntakeWithSensorsSubsystem2026 INSTANCE =
            new IntakeWithSensorsSubsystem2026();

    public enum IntakeMode {
        STOPPED,
        FORWARD
    }

    public enum ManualMotorTestMode {
        NONE,
        INTAKE_FORWARD,
        TRANSFER_FORWARD,
        FEEDER_FORWARD,
        INTAKE_REVERSE
    }

    /** Immutable per-volley shooting requests. Collection still uses its independent RPM settings. */
    public static final class ShotFeedPowers {
        public final double intake, transfer, feeder;
        public ShotFeedPowers(double intake, double transfer, double feeder) {
            for (double power : new double[]{intake, transfer, feeder}) {
                if (!Double.isFinite(power) || power < 0 || power > 1)
                    throw new IllegalArgumentException("Shot feed powers must be finite in [0,1]");
            }
            this.intake = intake;
            this.transfer = transfer;
            this.feeder = feeder;
        }
    }

    public static double INTAKE_FORWARD_RPM = 4000.0;
    public static double TRANSFER_FORWARD_RPM = 1500.0;//main value 4000 => 1000
    public static double FEEDER_FORWARD_RPM = 1000.0;
    public static double INTAKE_REVERSE_RPM = 3000.0;
    public static double TRANSFER_REVERSE_RPM = 700.0;
    public static double FEEDER_REVERSE_RPM = 700.0;
    public static boolean ENABLE_FULL_GATE_BACKOFF = true;
    public static double FULL_GATE_BACKOFF_RPM = 1750.0;
    public static double FULL_GATE_BACKOFF_SECONDS = 0.100;
    public static double SHOOT_INTAKE_POWER = 0.4; //0.5
    public static double SHOOT_TRANSFER_POWER = 0.4; //0.5
    public static double SHOOT_FEEDER_POWER = 0.3;
    // Captured on the first top-beam detection; applies only to collection, never shooting.
    public static double FEEDER_STOP_DELAY_MS = 0.0;
    // Direction is applied at Init. Stop and re-Init after changing it in Panels.
    public static DcMotorSimple.Direction FEEDER_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static boolean ENABLE_BALL_TRACKING = true;
    public static boolean RECONCILE_COUNT_AFTER_REVERSE = true;
    public static double POST_REVERSE_RESYNC_SECONDS = 0.10;
    // Reject brief lower-beam flashes before they can latch ball 3 or 4. Zero restores raw edges.
    public static double LOWER_COUNT_EDGE_CONFIRM_SECONDS = 0.04;
    public static double FOURTH_BALL_CONFIRM_SECONDS = 0.10;
    public static boolean ENABLE_ENTRY_EVIDENCE_GUARD = true;
    // After a feed or reset, balls that never moved produce no new beam edges.
    // Once the beams hold still this long, count the stack they show.
    public static double STATIONARY_RESYNC_SECONDS = 0.25;
    public static boolean ENABLE_SUSTAINED_BEAM_RECOVERY = true;
    public static double SUSTAINED_BEAM_CONFIRM_SECONDS = 0.10;
    // After the first ball arrives, reject brief holes in its middle-high blockage.
    public static double MIDDLE_HIGH_CLEAR_CONFIRM_SECONDS = 0.10; // Reject longer first-ball holes before rearming a second-ball edge.
    // Recover rapid arrivals when both upper beams stay blocked together.
    public static double UPPER_STACK_CONFIRM_SECONDS = 0.20;

    public static double GATE_CLOSED_POSITION = 0.35; //0.15 => 0.42
    public static double GATE_OPEN_POSITION = 0.1; //0.35 => 0.15

    private static final double ENCODER_TICKS_PER_MOTOR_REV = 28.0;
    private static final double SHAFT_REDUCTION = 3.0;

    private DcMotorEx intakeMotor;
    private DcMotorEx transferMotor;
    private DcMotorEx feederMotor;
    private DigitalChannel ballAtShooterBeam;
    private DigitalChannel ballInMiddleHighBeam;
    private DigitalChannel ballInMiddleLowBeam;
    private DigitalChannel ballAtIntakeEntryBeam;
    private Servo shooterGate;

    private IntakeMode intakeMode = IntakeMode.STOPPED;
    private boolean feedingToShooter;
    private ShotFeedPowers shotFeedPowers;
    private final org.firstinspires.ftc.teamcode.util.ShotPassCounter2026 shotPassCounter =
            new org.firstinspires.ftc.teamcode.util.ShotPassCounter2026();
    private boolean preparingShotGate;
    private boolean preopenGateWhenFull, gatePreopenedForFullInventory;
    private boolean fullGateBackoffActive, fullGateBackoffDone;
    private long fullGateBackoffStartNanos;
    private double fullGateBackoffElapsedSeconds;
    private String fullGateBackoffState = "DISABLED";
    private boolean waitingForShotPermission;
    private long shotGateCommandNanos;
    private boolean jamReversing;
    private boolean intakeOnlyOuttake, intakeOnlyFullPowerOuttake, previousReverseIntakeOnly;
    private int incomingEvidenceCount;
    private boolean entryHistory, entryClearObserved, entryPulseArmed=true, secondPositionConfirmed;
    private long entryPulseSinceNanos, entryClearSinceNanos;
    private boolean intakeCapacityOverrideHeld;
    private boolean shooterPositionOccupied;
    private boolean middleHighPositionOccupied;
    private boolean middleLowPositionOccupied;
    private boolean intakeEntryPositionOccupied;
    private boolean previousShooterBeamBroken;
    private boolean previousMiddleHighBeamBroken;
    private boolean previousMiddleLowBeamBroken;
    private boolean previousIntakeEntryBeamBroken;
    private boolean simulatedUpperStorageFull;
    private boolean previousFeedingToShooter;
    private boolean stationaryResyncPending;
    private boolean previousTrackingReverse, reverseResyncPending;
    private final long[] lowerEdgeSinceNanos = new long[4];
    private int previousBeamMask = -1;
    private long beamsStableSinceNanos;
    private final long[] blockedSinceNanos = new long[4];
    private long middleHighClearSinceNanos;
    private boolean middleHighEdgeArmed = true;
    private int confirmedBeamStackCount, ballCountRecoveryEvents;
    private int lastRecoveryFrom, lastRecoveryTo, lastRecoveryBeamMask;
    private String recoveryDecision = "NO_SAMPLE", lastRecoveryReason = "";
    private ManualMotorTestMode manualMotorTestMode =
            ManualMotorTestMode.NONE;
    private double appliedIntakeRpm;
    private double appliedTransferRpm;
    private double appliedIntakePower;
    private double appliedTransferPower;
    private double appliedFeederRpm, appliedFeederPower;
    private boolean feederBeamLatched, feederStoppedForBeam;
    private long feederBeamSinceNanos;
    private double activeFeederStopDelayMs;
    private int cachedBeamMask;
    private long beamSampleNanos;
    private String appliedControlMode = "UNAVAILABLE";

    private IntakeWithSensorsSubsystem2026() {
    }

    @Override
    public void initialize() {
        validateConfiguration();
        resetRuntimeState();

        intakeMotor = ActiveOpMode.hardwareMap().get(DcMotorEx.class, "intake_motor");
        transferMotor = ActiveOpMode.hardwareMap().get(DcMotorEx.class, "transfer_motor");
        feederMotor = ActiveOpMode.hardwareMap().get(DcMotorEx.class, "feeder_motor");
        ballAtShooterBeam = ActiveOpMode.hardwareMap().get(
                DigitalChannel.class,
                "ball_at_shooter"
        );
        ballInMiddleHighBeam = ActiveOpMode.hardwareMap().get(
                DigitalChannel.class,
                "ball_in_middle_high"
        );
        ballInMiddleLowBeam = ActiveOpMode.hardwareMap().get(
                DigitalChannel.class,
                "ball_in_middle_low"
        );
        ballAtIntakeEntryBeam = ActiveOpMode.hardwareMap().get(
                DigitalChannel.class,
                "ball_at_intake_entry"
        );
        shooterGate = ActiveOpMode.hardwareMap().get(Servo.class, "shooter_gate");

        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        feederMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Preserve the corresponding 2025 motor directions.
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        feederMotor.setDirection(FEEDER_DIRECTION);
        shooterGate.setDirection(Servo.Direction.REVERSE);
        ballAtShooterBeam.setMode(DigitalChannel.Mode.INPUT);
        ballInMiddleHighBeam.setMode(DigitalChannel.Mode.INPUT);
        ballInMiddleLowBeam.setMode(DigitalChannel.Mode.INPUT);
        ballAtIntakeEntryBeam.setMode(DigitalChannel.Mode.INPUT);
        synchronizePreviousBeamStates();
        shooterGate.setPosition(clippedGatePosition(GATE_CLOSED_POSITION));
        applyOutputs();
    }

    @Override
    public void periodic() {
        applyOutputs();
    }

    public void intakeForward() {
        manualMotorTestMode = ManualMotorTestMode.NONE;
        intakeMode = IntakeMode.FORWARD;
        if (simulatedUpperStorageFull) {
            shooterPositionOccupied = false;
            middleHighPositionOccupied = false;

            simulatedUpperStorageFull = false;
        }
    }

    public void stopIntake() {
        resetFullGateBackoff("STOPPED");
        intakeCapacityOverrideHeld = false;
        manualMotorTestMode = ManualMotorTestMode.NONE;
        feedingToShooter = false;
        waitingForShotPermission = false;
        shotFeedPowers = null;
        shotPassCounter.reset(0, 0, 0);
        setPreparingShotGate(false);
        jamReversing = false;
        intakeOnlyOuttake=false;intakeOnlyFullPowerOuttake=false;
        intakeMode = IntakeMode.STOPPED;
    }

    /** Bypasses only the intake capacity stop. Does not start a stopped intake or open the gate. */
    public void setIntakeCapacityOverrideHeld(boolean held) {
        intakeCapacityOverrideHeld = held;
    }

    /** Level override is separate from edge-triggered start; X has priority over every input here. */
    public void updateTeleopCollectionInputs(boolean startPressed, boolean controller2AHeld,
                                             boolean stopPressed, boolean reverseHeld, boolean flowerDown) {
        updateTeleopCollectionInputs(startPressed,controller2AHeld,stopPressed,reverseHeld,flowerDown,false);
    }

    public void updateTeleopCollectionInputs(boolean startPressed, boolean controller2AHeld,
                                             boolean stopPressed, boolean reverseHeld, boolean flowerDown,
                                             boolean fullPowerIntakeReverseHeld) {
        intakeOnlyFullPowerOuttake=false;
        if (stopPressed) {
            stopIntake();
            return;
        }
        if (startPressed || flowerDown) intakeForward();
        setIntakeCapacityOverrideHeld(controller2AHeld);
        setJamReversing(reverseHeld || fullPowerIntakeReverseHeld);
        intakeOnlyOuttake=reverseHeld || fullPowerIntakeReverseHeld;
        intakeOnlyFullPowerOuttake=fullPowerIntakeReverseHeld;
    }

    /**
     * Temporarily reverses all three motors while held. Releasing the button returns
     * to the previously selected STOPPED or FORWARD intake mode.
     */
    public void setJamReversing(boolean reversing) {
        manualMotorTestMode = ManualMotorTestMode.NONE;
        jamReversing = reversing;
        intakeOnlyOuttake=false;intakeOnlyFullPowerOuttake=false; // Explicit subsystem jam recovery retains all-stage reverse.
        if (reversing) setPreparingShotGate(false);
    }

    /**
     * Opens the gate and advances the transfer toward the shooter while true.
     * This intentional feed command bypasses both capacity-based motor stops.
     */
    public void setFeedingToShooter(boolean feeding) {
        setFeedingToShooter(feeding, null);
    }

    /** Null retains the existing live defaults used by autonomous and stationary experiments. */
    public void setFeedingToShooter(boolean feeding, ShotFeedPowers powers) {
        manualMotorTestMode = ManualMotorTestMode.NONE;
        if (feeding) setPreparingShotGate(false);
        if (feeding && !feedingToShooter) {
            clearTrackedBalls();
        }
        feedingToShooter = feeding;
        shotFeedPowers = feeding ? powers : null;
    }

    /** Pause collection behind a closed gate without changing the driver's selected intake mode. */
    public void setWaitingForShotPermission(boolean waiting) { waitingForShotPermission = waiting; }
    public boolean isWaitingForShotPermission() { return waitingForShotPermission; }

    /** Arm a fresh per-volley counter; zero preserves the old timed feed output path. */
    public void configureShotPassLimit(int limit, double blockedSeconds, double clearSeconds) {
        shotPassCounter.reset(limit, blockedSeconds, clearSeconds);
    }
    public int getDetectedShotPasses() { return shotPassCounter.getPasses(); }
    public boolean isShotPassLimitReached() { return shotPassCounter.isLimitReached(); }

    /** Open the blocker without feeding; all three motors are held at zero. */
    public void setPreparingShotGate(boolean preparing) {
        preparingShotGate = preparing;
        if (preparing) manualMotorTestMode = ManualMotorTestMode.NONE;
    }

    /** TeleOp opt-in only; opening this gate never requests motor feeding. */
    public void setPreopenGateWhenFull(boolean enabled) {
        if(!enabled)resetFullGateBackoff("DISABLED");
        preopenGateWhenFull=enabled;
    }
    public double getFullGateBackoffElapsedSeconds() { return fullGateBackoffElapsedSeconds; }
    public double getFullGateBackoffCommandRpm() { return fullGateBackoffActive?-FULL_GATE_BACKOFF_RPM:0; }
    public boolean isFullGateBackoffActive() { return fullGateBackoffActive; }
    public String getFullGateBackoffState() { return fullGateBackoffState; }
    public boolean isGatePreopenedForFullInventory() { return gatePreopenedForFullInventory; }
    public boolean isPreparingShotGate() { return preparingShotGate; }
    /** Timestamp of the continuous actual open-position command, including idle pre-opening. */
    public long getShotGateCommandNanos() { return shotGateCommandNanos; }

    /**
     * Test hook that reproduces both upper ball positions becoming occupied.
     * The intake motor keeps running, while the transfer stops. Calling
     * {@link #intakeForward()} clears only these simulated positions.
     */
    public void simulateUpperStorageFullForTesting() {
        if (intakeMode == IntakeMode.FORWARD
                && !jamReversing
                && !feedingToShooter) {
            shooterPositionOccupied = true;
            middleHighPositionOccupied = true;
            simulatedUpperStorageFull = true;
        }
    }

    /**
     * Diagnostic controls that run one motor at a time while keeping the
     * shooter gate closed. The selected command remains active until another
     * diagnostic command or {@link #stopAll()} is called.
     */
    public void runOnlyIntakeForward() {
        selectManualMotorTestMode(ManualMotorTestMode.INTAKE_FORWARD);
    }

    public void runOnlyTransferForward() {
        selectManualMotorTestMode(ManualMotorTestMode.TRANSFER_FORWARD);
    }

    public void runOnlyFeederForward() {
        selectManualMotorTestMode(ManualMotorTestMode.FEEDER_FORWARD);
    }

    public void runOnlyIntakeReverse() {
        selectManualMotorTestMode(ManualMotorTestMode.INTAKE_REVERSE);
    }

    public void stopAll() {
        resetRuntimeState();
        synchronizePreviousBeamStates();

        if (intakeMotor != null) {
            intakeMotor.setPower(0.0);
        }
        if (transferMotor != null) {
            transferMotor.setPower(0.0);
        }
        feederMotor.setPower(0.0);
        if (shooterGate != null) {
            shooterGate.setPosition(clippedGatePosition(GATE_CLOSED_POSITION));
        }
    }

    private void resetRuntimeState() {
        resetFullGateBackoff("DISABLED");
        preopenGateWhenFull=gatePreopenedForFullInventory=false;
        intakeCapacityOverrideHeld = false;
        previousTrackingReverse = reverseResyncPending = false;
        resetEntryEvidence(0);
        clearBeamConfirmation();
        shotGateCommandNanos = 0L;
        middleHighEdgeArmed = true;
        ballCountRecoveryEvents = lastRecoveryFrom = lastRecoveryTo = lastRecoveryBeamMask = 0;
        recoveryDecision = "NO_SAMPLE";
        lastRecoveryReason = "";
        intakeMode = IntakeMode.STOPPED;
        feedingToShooter = false;
        waitingForShotPermission = false;
        shotFeedPowers = null;
        shotPassCounter.reset(0, 0, 0);
        setPreparingShotGate(false);
        jamReversing = false;
        intakeOnlyOuttake=false;intakeOnlyFullPowerOuttake=false;
        shooterPositionOccupied = false;
        middleHighPositionOccupied = false;
        middleLowPositionOccupied = false;
        intakeEntryPositionOccupied = false;
        previousShooterBeamBroken = false;
        previousMiddleHighBeamBroken = false;
        previousMiddleLowBeamBroken = false;
        previousIntakeEntryBeamBroken = false;
        simulatedUpperStorageFull = false;
        previousFeedingToShooter = false;
        stationaryResyncPending = true;
        previousBeamMask = -1;
        beamsStableSinceNanos = 0L;
        manualMotorTestMode = ManualMotorTestMode.NONE;
        appliedIntakeRpm = 0.0;
        appliedTransferRpm = 0.0;
        appliedIntakePower = 0.0;
        appliedTransferPower = 0.0;
        appliedFeederRpm = appliedFeederPower = 0.0;
        resetFeederSeat();

        cachedBeamMask = 0;
        beamSampleNanos = 0L;
        appliedControlMode = "UNAVAILABLE";
    }

    private void applyOutputs() {
        applyOutputs(System.nanoTime());
    }

    private void applyOutputs(long nowNanos) {
        if (intakeMotor == null || transferMotor == null
                || ballAtShooterBeam == null
                || ballInMiddleHighBeam == null
                || ballInMiddleLowBeam == null
                || ballAtIntakeEntryBeam == null
                || shooterGate == null) {
            return;
        }

        updateBallTracking(nowNanos);
        updateFeederSeat(nowNanos);
        updateFullGateBackoff(nowNanos);
        if (feedingToShooter && !preparingShotGate && !isJamReversing()
                && manualMotorTestMode == ManualMotorTestMode.NONE)
            shotPassCounter.sample((cachedBeamMask & 1) != 0, beamSampleNanos);

        appliedIntakeRpm = 0.0;
        appliedTransferRpm = 0.0;
        appliedIntakePower = 0.0;
        appliedTransferPower = 0.0;
        appliedFeederRpm = appliedFeederPower = 0.0;

        double collectingIntakeRpm = shouldStopIntakeForCapacity()
                ? 0.0 : positiveRpm(INTAKE_FORWARD_RPM);
        double collectingTransferRpm = shouldStopTransferForCapacity()
                ? 0.0 : positiveRpm(TRANSFER_FORWARD_RPM);
        double collectingFeederRpm = feederStoppedForBeam ? 0.0 : positiveRpm(FEEDER_FORWARD_RPM);

        gatePreopenedForFullInventory = preopenGateWhenFull && getBallCount()>=4
                && !fullGateBackoffActive && (!ENABLE_FULL_GATE_BACKOFF || (validFullGateBackoffSettings() && fullGateBackoffDone))
                && intakeMode==IntakeMode.FORWARD && !intakeCapacityOverrideHeld
                && !isJamReversing() && !feedingToShooter && !preparingShotGate
                && manualMotorTestMode==ManualMotorTestMode.NONE;
        if (manualMotorTestMode != ManualMotorTestMode.NONE) {
            appliedControlMode = "VELOCITY";
            if (manualMotorTestMode == ManualMotorTestMode.INTAKE_FORWARD) {
                appliedIntakeRpm = positiveRpm(INTAKE_FORWARD_RPM);
            } else if (manualMotorTestMode
                    == ManualMotorTestMode.TRANSFER_FORWARD) {
                appliedTransferRpm = positiveRpm(TRANSFER_FORWARD_RPM);
            } else if (manualMotorTestMode == ManualMotorTestMode.FEEDER_FORWARD) {
                appliedFeederRpm = positiveRpm(FEEDER_FORWARD_RPM);
            } else if (manualMotorTestMode
                    == ManualMotorTestMode.INTAKE_REVERSE) {
                appliedIntakeRpm = -positiveRpm(INTAKE_REVERSE_RPM);
            }

            setMotorVelocities(appliedIntakeRpm, appliedTransferRpm, appliedFeederRpm);
            shooterGate.setPosition(clippedGatePosition(GATE_CLOSED_POSITION));
            shotGateCommandNanos=0L;
            return;
        }

        if (isJamReversing()) {
            if(intakeOnlyFullPowerOuttake) {
                appliedControlMode="POWER";
                appliedIntakePower=-1.0;
                intakeMotor.setPower(-1.0);
                transferMotor.setPower(0.0);
                feederMotor.setPower(0.0);
            } else {
                appliedControlMode = "VELOCITY";
                appliedIntakeRpm = -positiveRpm(INTAKE_REVERSE_RPM);
                appliedTransferRpm = intakeOnlyOuttake?0:-positiveRpm(TRANSFER_REVERSE_RPM);
                appliedFeederRpm = intakeOnlyOuttake?0:-positiveRpm(FEEDER_REVERSE_RPM);
                setMotorVelocities(appliedIntakeRpm, appliedTransferRpm, appliedFeederRpm);
            }
        } else if (fullGateBackoffActive) {
            appliedControlMode = "VELOCITY";
            appliedIntakeRpm=appliedTransferRpm=appliedFeederRpm=-FULL_GATE_BACKOFF_RPM;
            setMotorVelocities(appliedIntakeRpm,appliedTransferRpm,appliedFeederRpm);
        } else if (waitingForShotPermission) {
            appliedControlMode = "VELOCITY";
            setMotorVelocities(0.0, 0.0, 0.0);
        } else if (preparingShotGate) {
            appliedControlMode = "VELOCITY";
            setMotorVelocities(0.0, 0.0, 0.0);
        } else if (feedingToShooter && shotPassCounter.isLimitReached()) {
            // Close and stop in the same sensor/output update; do not wait for the OpMode loop.
            appliedControlMode = "VELOCITY";
            setMotorVelocities(0.0, 0.0, 0.0);
        } else if (feedingToShooter) {
            appliedControlMode = "POWER";
            appliedIntakePower = shotFeedPowers == null ? clippedPower(SHOOT_INTAKE_POWER) : shotFeedPowers.intake;
            appliedTransferPower = shotFeedPowers == null ? clippedPower(SHOOT_TRANSFER_POWER) : shotFeedPowers.transfer;
            appliedFeederPower = shotFeedPowers == null ? clippedPower(SHOOT_FEEDER_POWER) : shotFeedPowers.feeder;
            intakeMotor.setPower(appliedIntakePower);
            transferMotor.setPower(appliedTransferPower);
            feederMotor.setPower(appliedFeederPower);
        } else if (gatePreopenedForFullInventory) {
            appliedControlMode = "VELOCITY";
            setMotorVelocities(0.0,0.0,0.0);
        } else if (intakeMode == IntakeMode.FORWARD) {
            appliedControlMode = "VELOCITY";
            appliedIntakeRpm = collectingIntakeRpm;
            appliedTransferRpm = collectingTransferRpm;
            appliedFeederRpm = collectingFeederRpm;
            setMotorVelocities(appliedIntakeRpm, appliedTransferRpm, appliedFeederRpm);
        } else {
            appliedControlMode = "VELOCITY";
            setMotorVelocities(0.0, 0.0, 0.0);
        }

        boolean gateOpen=(preparingShotGate || feedingToShooter || gatePreopenedForFullInventory)
                && !fullGateBackoffActive && !isJamReversing() && (!waitingForShotPermission || gatePreopenedForFullInventory)
                && !(feedingToShooter && shotPassCounter.isLimitReached());
        shooterGate.setPosition(clippedGatePosition(gateOpen?GATE_OPEN_POSITION:GATE_CLOSED_POSITION));
        if(!gateOpen)shotGateCommandNanos=0L;
        else if(shotGateCommandNanos==0L)shotGateCommandNanos=nowNanos;

    }

    private void resetFullGateBackoff(String state) {
        fullGateBackoffActive=fullGateBackoffDone=false;
        fullGateBackoffStartNanos=0L;fullGateBackoffElapsedSeconds=0;fullGateBackoffState=state;
    }

    private void updateFullGateBackoff(long nowNanos) {
        if(!preopenGateWhenFull || !ENABLE_FULL_GATE_BACKOFF) { resetFullGateBackoff("DISABLED"); return; }
        if(!validFullGateBackoffSettings()) { resetFullGateBackoff("INVALID_SETTINGS"); return; }
        if(getBallCount()<4) { resetFullGateBackoff("WAITING_FOR_FOUR"); return; }
        if(feedingToShooter || isJamReversing() || intakeMode!=IntakeMode.FORWARD
                || intakeCapacityOverrideHeld || reverseResyncPending || manualMotorTestMode!=ManualMotorTestMode.NONE) {
            resetFullGateBackoff("INTERRUPTED");return;
        }
        if(fullGateBackoffDone) { fullGateBackoffState="COMPLETE";return; }
        if(!fullGateBackoffActive) {
            fullGateBackoffActive=true;fullGateBackoffStartNanos=nowNanos;fullGateBackoffState="BACKING_OFF";
        }
        fullGateBackoffElapsedSeconds=(nowNanos-fullGateBackoffStartNanos)/1e9;
        if(fullGateBackoffElapsedSeconds>=FULL_GATE_BACKOFF_SECONDS) {
            fullGateBackoffActive=false;fullGateBackoffDone=true;fullGateBackoffState="COMPLETE";
        }
    }
    private static boolean validFullGateBackoffSettings() {
        return Double.isFinite(FULL_GATE_BACKOFF_RPM) && FULL_GATE_BACKOFF_RPM>=0
                && Double.isFinite(FULL_GATE_BACKOFF_SECONDS) && FULL_GATE_BACKOFF_SECONDS>=0;
    }

    private void setMotorVelocities(double intakeMotorRpm, double transferMotorRpm, double feederMotorRpm) {
        intakeMotor.setVelocity(rpmToTicksPerSecond(
                intakeMotorRpm,
                ENCODER_TICKS_PER_MOTOR_REV
        ));
        transferMotor.setVelocity(rpmToTicksPerSecond(
                transferMotorRpm,
                ENCODER_TICKS_PER_MOTOR_REV
        ));
        feederMotor.setVelocity(rpmToTicksPerSecond(feederMotorRpm, ENCODER_TICKS_PER_MOTOR_REV));
    }

    private void resetFeederSeat() {
        feederBeamLatched = feederStoppedForBeam = false;
        feederBeamSinceNanos = 0;
        activeFeederStopDelayMs = 0;
    }

    private void updateFeederSeat(long nowNanos) {
        if (feedingToShooter || isJamReversing() || manualMotorTestMode != ManualMotorTestMode.NONE) {
            resetFeederSeat();
            return;
        }
        // Keep the detection latched through holes in a ball. A restored occupied top position
        // also supplies evidence when its beam happens to line up with a hole at startup.
        if (!feederBeamLatched && ((cachedBeamMask & 1) != 0 || shooterPositionOccupied)) {
            feederBeamLatched = true;
            feederBeamSinceNanos = nowNanos;
            activeFeederStopDelayMs = FEEDER_STOP_DELAY_MS;
        }
        if (feederBeamLatched && (nowNanos-feederBeamSinceNanos)/1e6 >= activeFeederStopDelayMs) {
            feederStoppedForBeam = true;
        }
    }

    private void selectManualMotorTestMode(ManualMotorTestMode mode) {
        intakeCapacityOverrideHeld = false;
        intakeMode = IntakeMode.STOPPED;
        feedingToShooter = false;
        waitingForShotPermission = false;
        shotFeedPowers = null;
        shotPassCounter.reset(0, 0, 0);
        setPreparingShotGate(false);
        jamReversing = false;
        intakeOnlyOuttake=false;intakeOnlyFullPowerOuttake=false;
        simulatedUpperStorageFull = false;
        manualMotorTestMode = mode;
    }

    private void updateBallTracking(long nowNanos) {
        boolean shooterBroken = isBallAtShooterBeamBroken();
        boolean middleHighBroken = isMiddleHighBeamBroken();
        boolean middleLowBroken = isMiddleLowBeamBroken();
        boolean intakeEntryBroken = isIntakeEntryBeamBroken();
        cachedBeamMask = (shooterBroken ? 1 : 0) | (middleHighBroken ? 2 : 0)
                | (middleLowBroken ? 4 : 0) | (intakeEntryBroken ? 8 : 0);
        beamSampleNanos = nowNanos;

        if (cachedBeamMask != previousBeamMask) {
            previousBeamMask = cachedBeamMask;
            beamsStableSinceNanos = beamSampleNanos;
        }
        if (previousFeedingToShooter && !feedingToShooter) {
            // If the gate never opened, the balls are still sitting on beams
            // that were already broken when the feed cleared the count.
            stationaryResyncPending = true;
            beamsStableSinceNanos = beamSampleNanos;
            clearBeamConfirmation();
        }
        previousFeedingToShooter = feedingToShooter;
        if (previousTrackingReverse && !isJamReversing() && RECONCILE_COUNT_AFTER_REVERSE) {
            reverseResyncPending = true;
            clearBeamConfirmation();
            beamsStableSinceNanos = nowNanos;
        }
        previousTrackingReverse = isJamReversing();
        if(previousTrackingReverse) previousReverseIntakeOnly=intakeOnlyOuttake;
        if (!RECONCILE_COUNT_AFTER_REVERSE) reverseResyncPending = false;

        boolean mayLatchNewBalls =
                ENABLE_BALL_TRACKING
                        && !feedingToShooter
                        && !preparingShotGate
                        && !isJamReversing()
                        && !fullGateBackoffActive
                        && manualMotorTestMode == ManualMotorTestMode.NONE;

        if(mayLatchNewBalls && !reverseResyncPending) updateEntryEvidence(intakeEntryBroken,nowNanos);
        else { entryPulseSinceNanos=entryClearSinceNanos=0;entryPulseArmed=true; }

        if (mayLatchNewBalls && reverseResyncPending) {
            recoveryDecision = "WAITING_POST_REVERSE_BEAMS";
            if ((nowNanos-beamsStableSinceNanos)/1e9 >= POST_REVERSE_RESYNC_SECONDS) {
                int previous=getBallCount();
                int observed=previousReverseIntakeOnly?Math.min(previous,intakeEntryBroken?4:3)
                        :stackedBeamCount(shooterBroken,middleHighBroken,middleLowBroken,intakeEntryBroken);
                occupyTopPositions(observed);
                resetEntryEvidence(observed);
                middleHighEdgeArmed=true;
                clearBeamConfirmation();
                stationaryResyncPending=reverseResyncPending=false;
                recoveryDecision="RECONCILED_POST_REVERSE";
                lastRecoveryReason=previousReverseIntakeOnly?"POST_INTAKE_OUTTAKE_STABLE_BEAMS":"POST_REVERSE_STABLE_BEAMS";
                lastRecoveryFrom=previous;lastRecoveryTo=observed;lastRecoveryBeamMask=cachedBeamMask;
                ballCountRecoveryEvents++;
            }
        } else if (mayLatchNewBalls) {
            confirmedBeamStackCount = 0;
            for (int bit = 0; bit < 4; bit++) {
                if ((cachedBeamMask & (1 << bit)) == 0) blockedSinceNanos[bit] = 0;
                else if (blockedSinceNanos[bit] == 0) blockedSinceNanos[bit] = nowNanos;
            }
            // Confirm each top-down position independently. Lower beam blips
            // cannot erase confirmation of upper positions. A gap stops the stack.
            for (int bit = 0; bit < 4; bit++) {
                if (blockedSinceNanos[bit] == 0
                        || (nowNanos-blockedSinceNanos[bit])/1e9 < SUSTAINED_BEAM_CONFIRM_SECONDS) break;
                confirmedBeamStackCount++;
            }
            /*
             * Each incoming ball passes the lower sensors before reaching its
             * final position. Only accept the next expected final position so
             * one ball cannot be counted several times while moving upward.
             */
            if (!shooterPositionOccupied
                    && shooterBroken
                    && !previousShooterBeamBroken) {
                shooterPositionOccupied = true;
                // The first ball is directly observed here even if its entry pulse was missed.
                // Do not credit it twice when that same entry pulse is still pending.
                if(incomingEvidenceCount==0 && !entryHistory && entryPulseSinceNanos==0 && !intakeEntryBroken)
                    incomingEvidenceCount=1;
                middleHighEdgeArmed = false;
                middleHighClearSinceNanos = 0;
            } else if (shooterPositionOccupied
                    && !middleHighPositionOccupied
                    && canLatchPosition(2)
                    && middleHighEdgeArmed
                    && middleHighBroken
                    && !previousMiddleHighBeamBroken) {
                middleHighPositionOccupied = true;
                secondPositionConfirmed=true;
                incomingEvidenceCount=Math.max(incomingEvidenceCount,2);
            } else if (shooterPositionOccupied
                    && middleHighPositionOccupied
                    && !middleLowPositionOccupied
                    && canLatchPosition(3)
                    && lowerEdgeConfirmed(2,middleLowBroken,previousMiddleLowBeamBroken,nowNanos)) {
                middleLowPositionOccupied = true;
                if(secondPositionConfirmed) incomingEvidenceCount=Math.max(incomingEvidenceCount,3);
            } else if (shooterPositionOccupied
                    && middleHighPositionOccupied
                    && middleLowPositionOccupied
                    && !intakeEntryPositionOccupied
                    && canLatchPosition(4)
                    && lowerEdgeConfirmed(3,intakeEntryBroken,previousIntakeEntryBeamBroken,nowNanos)) {
                intakeEntryPositionOccupied = true;
            }

            if (middleHighBroken || !shooterPositionOccupied) {
                middleHighClearSinceNanos = 0;
            } else {
                if (middleHighClearSinceNanos == 0) middleHighClearSinceNanos = nowNanos;
                if ((nowNanos-middleHighClearSinceNanos)/1e9 >= MIDDLE_HIGH_CLEAR_CONFIRM_SECONDS) {
                    middleHighEdgeArmed = true;
                }
            }

            recoveryDecision = "RECOVERY_DISABLED";
            if (ENABLE_SUSTAINED_BEAM_RECOVERY) {
                recoverBlockedStack(confirmedBeamStackCount);
                // A seated top ball can clear its beam as the stack shifts. Keep its
                // confirmed occupancy and require TWO sustained lower positions before recovery.
                double confirm=Math.max(SUSTAINED_BEAM_CONFIRM_SECONDS,UPPER_STACK_CONFIRM_SECONDS);
                if(shooterPositionOccupied && !shooterBroken
                        && beamConfirmedFor(1,confirm) && beamConfirmedFor(2,confirm)) {
                    int stack=beamConfirmedFor(3,Math.max(confirm,FOURTH_BALL_CONFIRM_SECONDS))?4:3;
                    if(stack>getBallCount()) recordStackRecovery(stack,"LATCHED_TOP_LOWER_STACK");
                }
                // Count a distinct, sustained incoming ball even when it is still at the
                // entry and the lower-position beam has cleared during stack compression.
                if(ENABLE_ENTRY_EVIDENCE_GUARD && entryHistory && getBallCount()>=2
                        && incomingEvidenceCount>getBallCount() && beamConfirmedFor(3,FOURTH_BALL_CONFIRM_SECONDS))
                    recordStackRecovery(incomingEvidenceCount,"QUALIFIED_ENTRY_STACK");
            }

            double stableSeconds = (beamSampleNanos - beamsStableSinceNanos) / 1e9;
            if (stationaryResyncPending
                    && stableSeconds >= STATIONARY_RESYNC_SECONDS) {
                stationaryResyncPending = false;
                // Retain the old one-shot fallback when ongoing recovery is
                // disabled. It must not bypass a longer configured new delay.
                if (!ENABLE_SUSTAINED_BEAM_RECOVERY) {
                    recoverBlockedStack(stackedBeamCount(shooterBroken, middleHighBroken,
                            middleLowBroken, intakeEntryBroken));
                }
            }
        } else {
            recoveryDecision = !ENABLE_BALL_TRACKING ? "TRACKING_DISABLED"
                    : feedingToShooter ? "FEEDING" : preparingShotGate ? "GATE_PREPARATION"
                    : isJamReversing() ? "REVERSING" : fullGateBackoffActive ? "FULL_GATE_BACKOFF" : "MANUAL_MOTOR_TEST";
            // Feeding/reversing/test time must not pre-qualify the next collection.
            clearBeamConfirmation();
            beamsStableSinceNanos = beamSampleNanos;
        }

        previousShooterBeamBroken = shooterBroken;
        previousMiddleHighBeamBroken = middleHighBroken;
        previousMiddleLowBeamBroken = middleLowBroken;
        previousIntakeEntryBeamBroken = intakeEntryBroken;
    }

    private void synchronizePreviousBeamStates() {
        previousShooterBeamBroken = isBallAtShooterBeamBroken();
        previousMiddleHighBeamBroken = isMiddleHighBeamBroken();
        previousMiddleLowBeamBroken = isMiddleLowBeamBroken();
        previousIntakeEntryBeamBroken = isIntakeEntryBeamBroken();
    }

    /**
     * Clears the latched occupancy model when a shooting feed begins.
     */
    public void clearTrackedBalls() {
        reverseResyncPending=false;
        resetFeederSeat();
        clearBeamConfirmation();
        resetEntryEvidence(0);
        middleHighEdgeArmed = true;
        shooterPositionOccupied = false;
        middleHighPositionOccupied = false;
        middleLowPositionOccupied = false;
        intakeEntryPositionOccupied = false;
        simulatedUpperStorageFull = false;
        stationaryResyncPending = false;
        synchronizePreviousBeamStates();
    }

    /**
     * Restores a top-down ball stack, primarily for autonomous-to-TeleOp
     * handoff. A count of one occupies the shooter position; additional balls
     * fill toward the intake entrance.
     */
    public void setBallCount(int count) {
        reverseResyncPending=false;
        resetFeederSeat();
        clearBeamConfirmation();
        middleHighEdgeArmed = true;
        occupyTopPositions(count);
        resetEntryEvidence(Math.max(0,Math.min(4,count)));
        simulatedUpperStorageFull = false;
        synchronizePreviousBeamStates();
    }

    private void occupyTopPositions(int count) {
        int clippedCount = Math.max(0, Math.min(4, count));
        shooterPositionOccupied = clippedCount >= 1;
        middleHighPositionOccupied = clippedCount >= 2;
        middleLowPositionOccupied = clippedCount >= 3;
        intakeEntryPositionOccupied = clippedCount >= 4;
    }

    /** Broken beams counted down from the shooter, stopping at the first gap. */
    private static int stackedBeamCount(
            boolean shooterBroken,
            boolean middleHighBroken,
            boolean middleLowBroken,
            boolean intakeEntryBroken
    ) {
        if (!shooterBroken) {
            return 0;
        }
        if (!middleHighBroken) {
            return 1;
        }
        if (!middleLowBroken) {
            return 2;
        }
        return intakeEntryBroken ? 4 : 3;
    }

    private boolean shouldStopTransferForCapacity() {
        return simulatedUpperStorageFull
                || (ENABLE_BALL_TRACKING && isUpperStorageFull());
    }

    private boolean shouldStopIntakeForCapacity() {
        return isIntakeCapacityReached() && !intakeCapacityOverrideHeld;
    }

    private void recoverBlockedStack(int count) {
        int previous = getBallCount();
        if(ENABLE_ENTRY_EVIDENCE_GUARD && entryHistory) count=Math.min(count,entryEvidenceLimit());
        if (count <= previous) {
            recoveryDecision = "NO_ADDITIONAL_CONFIRMED_POSITIONS";
            return;
        }
        String reason = "SUSTAINED_STACK";

        // A rapid second ball can keep middle-high blocked before the
        // first ball reaches the shooter, so a fresh edge may never arrive.
        if (previous == 1 && count >= 2) {
            boolean normalSecondBall = middleHighEdgeArmed
                    && blockedSinceNanos[1] > blockedSinceNanos[0];

            if (!normalSecondBall) {
                if (blockedSinceNanos[0] == 0 || blockedSinceNanos[1] == 0) {
                    recoveryDecision = "WAITING_UPPER_BEAMS";
                    return;
                }

                long bothBlockedSince = Math.max(blockedSinceNanos[0], blockedSinceNanos[1]);
                double bothBlockedSeconds = (beamSampleNanos - bothBlockedSince) / 1e9;
                if (bothBlockedSeconds < UPPER_STACK_CONFIRM_SECONDS) {
                    recoveryDecision = "WAITING_UPPER_OVERLAP_TIMER";
                    return;
                }

                // Recover the missed second ball first.
                count = 2;
                reason = "UPPER_OVERLAP_TIMER";
            } else {
                reason = "REARMED_UPPER_STACK";
            }
        }

        recordStackRecovery(count,reason);
    }

    private int entryEvidenceLimit() {
        // A fresh rearmed second-position edge establishes a real upper pair;
        // a following lower position may arrive without a clean entry gap.
        return secondPositionConfirmed?Math.max(incomingEvidenceCount,3):incomingEvidenceCount;
    }

    private boolean canLatchPosition(int count) {
        return !ENABLE_ENTRY_EVIDENCE_GUARD || !entryHistory || incomingEvidenceCount>=count
                || (count==2 && middleHighEdgeArmed)
                || (count==3 && secondPositionConfirmed && incomingEvidenceCount>=2);
    }
    private void resetEntryEvidence(int count) {
        incomingEvidenceCount=count;entryHistory=false;entryClearObserved=false;entryPulseArmed=true;
        secondPositionConfirmed=count>=2;
        entryPulseSinceNanos=entryClearSinceNanos=0;
    }
    private void updateEntryEvidence(boolean broken,long now) {
        if(broken) {
            // A newly observed blockage after at least20ms clear is a distinct arrival.
            if(entryClearSinceNanos!=0 && (now-entryClearSinceNanos)/1e9>=.02) { entryPulseArmed=true;entryClearObserved=true; }
            entryClearSinceNanos=0;
            if(entryPulseSinceNanos==0)entryPulseSinceNanos=now;
            if(entryPulseArmed && (now-entryPulseSinceNanos)/1e9>=.02) creditEntryArrival();
        } else {
            if(entryPulseArmed && entryPulseSinceNanos!=0 && (now-entryPulseSinceNanos)/1e9>=.02) creditEntryArrival();
            entryPulseSinceNanos=0;
            if(entryClearSinceNanos==0)entryClearSinceNanos=now;
            if((now-entryClearSinceNanos)/1e9>=.02) { entryPulseArmed=true;entryClearObserved=true; }
        }
    }
    private void creditEntryArrival() {
        if(!entryHistory && getBallCount()>=2) incomingEvidenceCount=Math.max(incomingEvidenceCount,getBallCount());
        incomingEvidenceCount=Math.min(4,incomingEvidenceCount+1);
        entryHistory=entryHistory||entryClearObserved;entryPulseArmed=false;
    }

    private boolean beamConfirmedFor(int bit,double seconds) {
        return blockedSinceNanos[bit]!=0 && (beamSampleNanos-blockedSinceNanos[bit])/1e9>=seconds;
    }

    private void recordStackRecovery(int count,String reason) {
        int previous=getBallCount();
        // The explicit missing-top stack path already requires two/three independent lower beams
        // held for200ms. Preserve that recovery when arrivals merged at the entry sensor.
        if(ENABLE_ENTRY_EVIDENCE_GUARD && entryHistory && !"LATCHED_TOP_LOWER_STACK".equals(reason))
            count=Math.min(count,entryEvidenceLimit());
        if(count>=4 && !beamConfirmedFor(3,FOURTH_BALL_CONFIRM_SECONDS)) count=3;
        if(count<=previous) return;
        recoveryDecision = "RECOVERED";
        lastRecoveryReason = reason;
        lastRecoveryFrom = previous;
        lastRecoveryTo = count;
        lastRecoveryBeamMask = cachedBeamMask;
        ballCountRecoveryEvents++;
        occupyTopPositions(count);
        if(!entryHistory || (secondPositionConfirmed&&count>=3)) incomingEvidenceCount=Math.max(incomingEvidenceCount,count); // Establish a sensor-recovered stationary baseline.
    }

    private boolean lowerEdgeConfirmed(int bit, boolean broken, boolean wasBroken, long nowNanos) {
        if (!Double.isFinite(LOWER_COUNT_EDGE_CONFIRM_SECONDS) || LOWER_COUNT_EDGE_CONFIRM_SECONDS < 0
                || !Double.isFinite(FOURTH_BALL_CONFIRM_SECONDS) || FOURTH_BALL_CONFIRM_SECONDS < 0) {
            lowerEdgeSinceNanos[bit]=0;return false;
        }
        if (!broken) { lowerEdgeSinceNanos[bit]=0; return false; }
        if (!wasBroken) lowerEdgeSinceNanos[bit]=nowNanos;
        if(lowerEdgeSinceNanos[bit]==0 && ENABLE_ENTRY_EVIDENCE_GUARD && entryHistory && canLatchPosition(bit+1))
            lowerEdgeSinceNanos[bit]=blockedSinceNanos[bit];
        if (lowerEdgeSinceNanos[bit]==0) return false;
        double confirm=bit==3?Math.max(LOWER_COUNT_EDGE_CONFIRM_SECONDS,FOURTH_BALL_CONFIRM_SECONDS):LOWER_COUNT_EDGE_CONFIRM_SECONDS;
        if ((nowNanos-lowerEdgeSinceNanos[bit])/1e9 < confirm) return false;
        lowerEdgeSinceNanos[bit]=0;
        return true;
    }

    private void clearBeamConfirmation() {
        for (int bit=0;bit<4;bit++) lowerEdgeSinceNanos[bit]=0;
        middleHighClearSinceNanos = 0;
        for (int bit = 0; bit < 4; bit++) blockedSinceNanos[bit] = 0;
        confirmedBeamStackCount = 0;
    }

    public static void validateConfiguration() {
        if(!validFullGateBackoffSettings())throw new IllegalArgumentException("Full-gate backoff RPM/time must be finite and nonnegative");
        if (FEEDER_DIRECTION == null) throw new IllegalArgumentException("Feeder direction must be set before Init");
        if (!Double.isFinite(FEEDER_FORWARD_RPM) || FEEDER_FORWARD_RPM < 0
                || !Double.isFinite(FEEDER_REVERSE_RPM) || FEEDER_REVERSE_RPM < 0
                || !Double.isFinite(SHOOT_FEEDER_POWER) || SHOOT_FEEDER_POWER < 0 || SHOOT_FEEDER_POWER > 1
                || !Double.isFinite(FEEDER_STOP_DELAY_MS) || FEEDER_STOP_DELAY_MS < 0) {
            throw new IllegalArgumentException("Feeder RPM/delay must be finite and nonnegative; shooting power must be in [0,1]");
        }
        if (!Double.isFinite(POST_REVERSE_RESYNC_SECONDS) || POST_REVERSE_RESYNC_SECONDS < 0
                || !Double.isFinite(LOWER_COUNT_EDGE_CONFIRM_SECONDS) || LOWER_COUNT_EDGE_CONFIRM_SECONDS < 0
                || !Double.isFinite(FOURTH_BALL_CONFIRM_SECONDS) || FOURTH_BALL_CONFIRM_SECONDS < 0)
            throw new IllegalArgumentException("Reverse resync and lower count edge times must be finite and nonnegative");
        if (!Double.isFinite(STATIONARY_RESYNC_SECONDS) || STATIONARY_RESYNC_SECONDS < 0
                || !Double.isFinite(SUSTAINED_BEAM_CONFIRM_SECONDS) || SUSTAINED_BEAM_CONFIRM_SECONDS < 0
                || !Double.isFinite(MIDDLE_HIGH_CLEAR_CONFIRM_SECONDS) || MIDDLE_HIGH_CLEAR_CONFIRM_SECONDS < 0
                || !Double.isFinite(UPPER_STACK_CONFIRM_SECONDS) || UPPER_STACK_CONFIRM_SECONDS < 0)
            throw new IllegalArgumentException("Intake beam confirmation times must be finite and nonnegative");
    }

    private static double positiveRpm(double rpm) {
        return Math.max(0.0, rpm);
    }

    private static double rpmToTicksPerSecond(double rpm, double ticksPerRevolution) {
        return rpm * ticksPerRevolution / 60.0;
    }

    private static double ticksPerSecondToRpm(double ticksPerSecond, double ticksPerRevolution) {
        return ticksPerSecond * 60.0 / ticksPerRevolution;
    }

    private static double clippedGatePosition(double position) {
        return Range.clip(position, 0.0, 1.0);
    }

    private static double clippedPower(double power) {
        return Range.clip(power, 0.0, 1.0);
    }

    public IntakeMode getIntakeMode() {
        return intakeMode;
    }

    public boolean isBallAtShooterBeamBroken() {
        return ballAtShooterBeam != null && !ballAtShooterBeam.getState();
    }

    public boolean isMiddleHighBeamBroken() {
        return ballInMiddleHighBeam != null
                && !ballInMiddleHighBeam.getState();
    }

    public boolean isMiddleLowBeamBroken() {
        return ballInMiddleLowBeam != null
                && !ballInMiddleLowBeam.getState();
    }

    public boolean isIntakeEntryBeamBroken() {
        return ballAtIntakeEntryBeam != null
                && !ballAtIntakeEntryBeam.getState();
    }

    public boolean isShooterPositionOccupied() {
        return shooterPositionOccupied;
    }

    public boolean isMiddleHighPositionOccupied() {
        return middleHighPositionOccupied;
    }

    public boolean isMiddleLowPositionOccupied() {
        return middleLowPositionOccupied;
    }

    public boolean isIntakeEntryPositionOccupied() {
        return intakeEntryPositionOccupied;
    }

    /**
     * Autonomous pickup only: cancel the whole approach/wait/retry when four balls are counted.
     * The callback must also break any Pedro path left running by an earlier timed-out child.
     * Check before advancing the child so a newly full robot cannot start the next retry leg.
     */
    public Command collectUntilFull(Command collection, Runnable onFull) {
        return new Command() {
            private boolean done, childStarted;
            {
                addRequirements(collection.getRequirements());
                setInterruptible(collection.getInterruptible());
            }

            @Override public void start() {
                done = childStarted = false;
                if (getBallCount() >= 4) {
                    finish(true, true);
                } else {
                    childStarted = true;
                    collection.start();
                }
            }

            @Override public void update() {
                if (done) return;
                if (getBallCount() >= 4) {
                    finish(true, true);
                    return;
                }
                collection.update();
                if (getBallCount() >= 4) finish(true, true);
                else if (collection.isDone()) finish(false, false);
            }

            private void finish(boolean interrupted, boolean full) {
                if (done) return;
                done = true;
                if (childStarted) collection.stop(interrupted);
                childStarted = false;
                if (full) onFull.run();
            }

            @Override public boolean isDone() { return done; }
            @Override public void stop(boolean interrupted) { finish(interrupted, false); }
        }.named("Autonomous collect until full");
    }

    public int getIncomingBallEvidenceCount() { return incomingEvidenceCount; }
    public boolean hasEntryArrivalHistory() { return entryHistory; }
    public int getBallCount() {
        int count = 0;
        if (shooterPositionOccupied) {
            count++;
        }
        if (middleHighPositionOccupied) {
            count++;
        }
        if (middleLowPositionOccupied) {
            count++;
        }
        if (intakeEntryPositionOccupied) {
            count++;
        }
        return count;
    }

    public boolean isUpperStorageFull() {
        return shooterPositionOccupied && middleHighPositionOccupied;
    }

    public boolean isTransferStoppedForCapacity() {
        return shouldStopTransferForCapacity();
    }

    public boolean isIntakeStoppedForCapacity() {
        return shouldStopIntakeForCapacity();
    }

    public boolean isIntakeCapacityReached() { return ENABLE_BALL_TRACKING && getBallCount() >= 4; }
    public boolean isIntakeCapacityOverrideHeld() { return intakeCapacityOverrideHeld; }
    public boolean isIntakeCapacityOverrideActive() {
        return intakeCapacityOverrideHeld && intakeMode == IntakeMode.FORWARD
                && !feedingToShooter && !jamReversing && manualMotorTestMode == ManualMotorTestMode.NONE;
    }
    public int getConfirmedBeamStackCount() { return confirmedBeamStackCount; }
    public int getBallCountRecoveryEvents() { return ballCountRecoveryEvents; }
    public int getLastRecoveryFrom() { return lastRecoveryFrom; }
    public int getLastRecoveryTo() { return lastRecoveryTo; }
    public int getLastRecoveryBeamMask() { return lastRecoveryBeamMask; }
    public String getRecoveryDecision() { return recoveryDecision; }
    public String getLastRecoveryReason() { return lastRecoveryReason; }
    public boolean isMiddleHighEdgeArmed() { return middleHighEdgeArmed; }
    /** Cached beam-sample timers only; diagnostics never add hardware reads. */
    public double getMiddleHighClearSeconds() {
        return middleHighClearSinceNanos == 0L ? 0.0
                : Math.max(0.0, (beamSampleNanos - middleHighClearSinceNanos) / 1e9);
    }
    public double getUpperOverlapSeconds() {
        if (blockedSinceNanos[0] == 0L || blockedSinceNanos[1] == 0L) return 0.0;
        return Math.max(0.0, (beamSampleNanos - Math.max(blockedSinceNanos[0], blockedSinceNanos[1])) / 1e9);
    }
    /** Uses the same cached sample time as the mask, without reading hardware again. */
    public double getBeamBlockedSeconds(int bit) {
        return blockedSinceNanos[bit] == 0 ? 0.0 : (beamSampleNanos-blockedSinceNanos[bit])/1e9;
    }

    public boolean isUpperStorageFullSimulated() {
        return simulatedUpperStorageFull;
    }

    public boolean isFeedingToShooter() {
        return feedingToShooter;
    }

    public boolean isJamReversing() {
        return jamReversing;
    }

    public ManualMotorTestMode getManualMotorTestMode() {
        return manualMotorTestMode;
    }

    public double getAppliedIntakeRpm() {
        return appliedIntakeRpm;
    }

    public double getAppliedTransferRpm() {
        return appliedTransferRpm;
    }

    public double getAppliedIntakePower() {
        return appliedIntakePower;
    }

    public double getAppliedTransferPower() {
        return appliedTransferPower;
    }

    public double getAppliedFeederRpm() { return appliedFeederRpm; }
    public double getAppliedFeederPower() { return appliedFeederPower; }
    public boolean isFeederStoppedForBeam() { return feederStoppedForBeam; }
    public boolean isFeederBeamLatched() { return feederBeamLatched; }
    public double getActiveFeederStopDelayMs() { return activeFeederStopDelayMs; }
    public double getFeederSeatElapsedMs() {
        return feederBeamLatched ? Math.max(0, beamSampleNanos-feederBeamSinceNanos)/1e6 : Double.NaN;
    }
    public double getMeasuredFeederMotorRpm() {
        return ticksPerSecondToRpm(feederMotor.getVelocity(), ENCODER_TICKS_PER_MOTOR_REV);
    }
    public double getMeasuredFeederShaftRpm() { return getMeasuredFeederMotorRpm()/SHAFT_REDUCTION; }
    public double getFeederControllerPowerReadback() { return feederMotor.getPower(); }

    public double getMeasuredIntakeMotorRpm() {
        if (intakeMotor == null) {
            return 0.0;
        }
        return ticksPerSecondToRpm(
                intakeMotor.getVelocity(),
                ENCODER_TICKS_PER_MOTOR_REV
        );
    }

    public double getMeasuredTransferMotorRpm() {
        if (transferMotor == null) {
            return 0.0;
        }
        return ticksPerSecondToRpm(
                transferMotor.getVelocity(),
                ENCODER_TICKS_PER_MOTOR_REV
        );
    }

    public double getMeasuredIntakeShaftRpm() {
        return getMeasuredIntakeMotorRpm() / SHAFT_REDUCTION;
    }

    public double getMeasuredTransferShaftRpm() {
        return getMeasuredTransferMotorRpm() / SHAFT_REDUCTION;
    }

    public double getGatePosition() {
        return shooterGate == null
                ? clippedGatePosition(GATE_CLOSED_POSITION)
                : shooterGate.getPosition();
    }

    // Reuse the normal control loop's sensor sample; logging adds no digital reads.
    public int getCachedBeamMask() { return cachedBeamMask; }
    public long getBeamSampleNanos() { return beamSampleNanos; }
    public String getAppliedControlMode() { return appliedControlMode; }
    public double getShaftReduction() { return SHAFT_REDUCTION; }
    public double getIntakeControllerPowerReadback() {
        return intakeMotor == null ? Double.NaN : intakeMotor.getPower();
    }
    public double getTransferControllerPowerReadback() {
        return transferMotor == null ? Double.NaN : transferMotor.getPower();
    }
}

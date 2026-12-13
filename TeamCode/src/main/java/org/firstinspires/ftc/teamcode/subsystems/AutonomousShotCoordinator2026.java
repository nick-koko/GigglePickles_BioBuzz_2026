package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import org.firstinspires.ftc.teamcode.logging.RobotLogging2026;
import dev.nextftc.core.commands.Command;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem2026.FarHelpObservation;

/** Releases path sequencing independently of feed duration; owns autonomous gate preparation. */
@Configurable
public final class AutonomousShotCoordinator2026 {
    public static boolean PREOPEN_GATE_DURING_INIT = true;
    public static boolean PREOPEN_GATE_WHEN_STOPPED = true;
    public static double GATE_PREOPEN_MAX_TRANSLATION_IPS = 2.0;
    public static double GATE_PREOPEN_MAX_ROTATION_DEG_S = 10.0;

    public static double FAR_HELP_MAX_WAIT_SECONDS = 1.0;
    public static double FAR_HELP_LATEST_SHOT_SECONDS = 27.0;

    private final ShotSequenceController2026 shots;
    private final AutonomousShooterRpm2026 rpm;
    private final RobotLogging2026 logging;
    private Runnable completion;
    private boolean gatePreparationAllowed, gatePreopened;

    public AutonomousShotCoordinator2026(ShotSequenceController2026 shots,
                                        AutonomousShooterRpm2026 rpm, RobotLogging2026 logging) {
        this.shots = shots;
        this.rpm = rpm;
        this.logging = logging;
    }

    public void prepareGateDuringInit() {
        validateConfiguration();
        gatePreparationAllowed = true;
        setGatePrepared(PREOPEN_GATE_DURING_INIT, "INIT");
    }

    /** Arm only after arriving at a shooting location; driving/collection/parking disarms it. */
    public void setGatePreparationAllowed(boolean allowed) {
        gatePreparationAllowed = allowed;
        if (!allowed && !shots.isActive()) setGatePrepared(false, "LEAVING_SHOT_LOCATION");
    }

    /** Called before shots.update(). Does not add a motion gate to the actual shot request. */
    public void updateGatePreparation(double vx, double vy, double omegaDegreesPerSecond) {
        if (shots.isActive()) return;
        boolean stopped = Double.isFinite(vx) && Double.isFinite(vy)
                && Double.isFinite(omegaDegreesPerSecond)
                && Math.hypot(vx, vy) <= GATE_PREOPEN_MAX_TRANSLATION_IPS
                && Math.abs(omegaDegreesPerSecond) <= GATE_PREOPEN_MAX_ROTATION_DEG_S;
        setGatePrepared(PREOPEN_GATE_WHEN_STOPPED && gatePreparationAllowed && stopped,
                stopped ? "STOPPED_AT_SHOT_LOCATION" : "MOVING_OR_INVALID_VELOCITY");
    }

    private void setGatePrepared(boolean prepared, String reason) {
        shots.prepareAutonomousGate(prepared);
        if (prepared != gatePreopened) {
            gatePreopened = prepared;
            logging.event("AUTON_GATE_PREOPEN", "open=" + prepared + " reason=" + reason);
        }
    }

    public static void validateConfiguration() {
        if (!Double.isFinite(FAR_HELP_MAX_WAIT_SECONDS) || FAR_HELP_MAX_WAIT_SECONDS < 0
                || !Double.isFinite(FAR_HELP_LATEST_SHOT_SECONDS) || FAR_HELP_LATEST_SHOT_SECONDS <= 0)
            throw new IllegalArgumentException("Invalid FAR help wait/cutoff seconds");
        if (!Double.isFinite(GATE_PREOPEN_MAX_TRANSLATION_IPS) || GATE_PREOPEN_MAX_TRANSLATION_IPS < 0
                || !Double.isFinite(GATE_PREOPEN_MAX_ROTATION_DEG_S) || GATE_PREOPEN_MAX_ROTATION_DEG_S < 0)
            throw new IllegalArgumentException("Autonomous gate preopen speed limits must be finite and nonnegative");
    }

    public Command shoot(double departureDelayFromFeedStartSeconds) {
        return shoot(departureDelayFromFeedStartSeconds, () -> {});
    }

    public Command shoot(double departureDelayFromFeedStartSeconds, Runnable afterFeed) {
        return shoot(departureDelayFromFeedStartSeconds, afterFeed, () -> true, () -> {}, () -> {});
    }

    /** Evaluate readiness, log its result and request feeding in the same command update. */
    public Command shoot(double departureDelayFromFeedStartSeconds, Runnable afterFeed,
                         BooleanSupplier ready, Runnable beginWaiting, Runnable readinessAccepted) {
        if (!Double.isFinite(departureDelayFromFeedStartSeconds) || departureDelayFromFeedStartSeconds < 0)
            throw new IllegalArgumentException("Shot departure delay must be finite and nonnegative");
        return new ShotCommand(departureDelayFromFeedStartSeconds, afterFeed, ready, beginWaiting, readinessAccepted);
    }

    /**
     * Gate only the help volley after a CLOSE timeout. Recheck vision until the shot request,
     * preserving normal feed-relative departure once that request has started.
     */
    public Command farHelpShot(Command shot, DoubleSupplier elapsedSincePlay) {
        if (!(shot instanceof ShotCommand))
            throw new IllegalArgumentException("FAR help requires a coordinator shot command");
        return new FarHelpShotCommand((ShotCommand)shot, elapsedSincePlay,
                HiveVisionSubsystem2026.INSTANCE::getFarHelpObservation);
    }

    /** Same bounded help policy for a third-tip rescue on the NEAR side. */
    public Command nearHelpShot(Command shot, DoubleSupplier elapsedSincePlay) {
        if (!(shot instanceof ShotCommand))
            throw new IllegalArgumentException("NEAR help requires a coordinator shot command");
        return new FarHelpShotCommand((ShotCommand)shot, elapsedSincePlay,
                HiveVisionSubsystem2026.INSTANCE::getNearHelpObservation);
    }

    enum FarHelpDecision { WAIT, SHOOT_UP, SHOOT_UNAVAILABLE, PARK }

    static FarHelpDecision decideFarHelp(FarHelpObservation observation, double waited, double elapsed) {
        if (elapsed >= FAR_HELP_LATEST_SHOT_SECONDS) return FarHelpDecision.PARK;
        if (observation == FarHelpObservation.UP) return FarHelpDecision.SHOOT_UP;
        if (observation == FarHelpObservation.UNAVAILABLE) return FarHelpDecision.SHOOT_UNAVAILABLE;
        return waited >= FAR_HELP_MAX_WAIT_SECONDS ? FarHelpDecision.PARK : FarHelpDecision.WAIT;
    }

    final class FarHelpShotCommand extends Command {
        private final DoubleSupplier elapsedSincePlay;
        private final ShotCommand guarded;
        private Supplier<FarHelpObservation> observation;
        private long startedNanos;
        private boolean done, permitted;
        private FarHelpDecision decision;
        FarHelpShotCommand(ShotCommand original, DoubleSupplier elapsedSincePlay,
                           Supplier<FarHelpObservation> observation) {
            this.elapsedSincePlay = elapsedSincePlay;
            this.observation = observation;
            guarded = new ShotCommand(original.departureDelay, original.afterFeed,
                    () -> permitted && original.ready.getAsBoolean(),
                    original.beginWaiting, original.readinessAccepted);
        }
        @Override public void start() {
            done = permitted = false;
            decision = null;
            startedNanos = System.nanoTime();
            setGatePreparationAllowed(false);
            IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake();
            // Start the ordinary turret readiness clock, with feeding still disallowed.
            guarded.start();
            update();
        }
        @Override public void update() {
            if (done) return;
            if (!guarded.requested) {
                FarHelpObservation observed = observation.get();
                FarHelpDecision next = decideFarHelp(observed, (System.nanoTime()-startedNanos)/1e9,
                        elapsedSincePlay.getAsDouble());
                if (next != decision) {
                    decision = next;
                    logging.event("FAR_HELP_SHOT_DECISION", "decision=" + next + " observation=" + observed
                            + " waited_s=" + (System.nanoTime()-startedNanos)/1e9
                            + " elapsed_s=" + elapsedSincePlay.getAsDouble());
                }
                if (decision == FarHelpDecision.PARK) {
                    guarded.stop(true);
                    done = true;
                    return;
                }
                permitted = decision != FarHelpDecision.WAIT;
            }
            guarded.update();
            done = guarded.isDone();
        }
        @Override public boolean isDone() { return done; }
        @Override public void stop(boolean interrupted) {
            if (interrupted) guarded.stop(true);
            done = true;
        }
    }

    public final class ShotCommand extends Command {
        private final double departureDelay;
        private final Runnable afterFeed, beginWaiting, readinessAccepted;
        private final BooleanSupplier ready;
        private boolean requested, done;

        private ShotCommand(double delay, Runnable afterFeed, BooleanSupplier ready,
                            Runnable beginWaiting, Runnable readinessAccepted) {
            departureDelay = delay;
            this.afterFeed = afterFeed;
            this.ready = ready;
            this.beginWaiting = beginWaiting;
            this.readinessAccepted = readinessAccepted;
        }

        @Override public void start() {
            requested = done = false;
            beginWaiting.run();
            update();
        }

        @Override public void update() {
            if (done) return;
            if (!requested) {
                if (completion != null || shots.isActive() || !ready.getAsBoolean()) return;
                readinessAccepted.run();
                rpm.holdVolleyRpm();
                completion = afterFeed;
                gatePreparationAllowed = false; // Do not reopen automatically after this volley finishes.
                gatePreopened = false;
                shots.start(rpm.getVolleyFeedPowers());
                requested = true;
                logging.event("SHOT_DEPARTURE_DELAY", "sequence=" + shots.getSequenceCount()
                        + " delay_s=" + departureDelay);
                // Reuse a gate command issued during Init/arrival instead of restarting its delay.
                shots.update();
            }
            if (shots.getFeedStartNanos() == 0L ? shots.isActive() : feedElapsedSeconds() < departureDelay) return;
            done = true;
            logging.event("SHOT_DEPARTURE_RELEASE", "sequence=" + shots.getSequenceCount()
                    + " feed_elapsed_s=" + feedElapsedSeconds()
                    + " request_elapsed_s=" + (System.nanoTime() - shots.getSequenceStartNanos()) / 1e9);
        }

        @Override public boolean isDone() { return done; }
        @Override public void stop(boolean interrupted) {
            if (interrupted) {
                done = true;
                AutonomousShotCoordinator2026.this.cancel();
            }
        }
    }

    private double feedElapsedSeconds() {
        long start = shots.getFeedStartNanos();
        return start == 0L ? Double.NaN : (System.nanoTime() - start) / 1e9;
    }

    /** Called after shots.update() each loop, even after the path has departed. */
    public void update() {
        if (completion == null || shots.isActive()) return;
        Runnable finished = completion;
        completion = null;
        rpm.releaseVolleyRpm();
        if (ShotSequenceController2026.isNormalCompletionReason(shots.getEndReason()) || shots.getActiveFeedSeconds() == 0) finished.run();
    }

    public void cancel() {
        gatePreparationAllowed = gatePreopened = false;
        completion = null;
        shots.cancel();
        rpm.releaseVolleyRpm();
    }
}

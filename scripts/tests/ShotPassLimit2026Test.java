import java.lang.reflect.*;
import com.qualcomm.robotcore.hardware.*;
import dev.nextftc.core.commands.Command;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.logging.*;
import org.firstinspires.ftc.teamcode.util.ShotPassCounter2026;

/** Deterministic beam traces and production gate/motor outputs, not inferred scoring. */
public final class ShotPassLimit2026Test {
    private static final IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
    private static final double[] power = new double[3], velocity = new double[3];
    private static boolean blocked;
    private static double gate;
    private static long sampleTime;
    private static int checks;
    private static Method outputs;

    public static void main(String[] args) throws Exception {
        counterNoise(); install();
        ShotSequenceController2026.FEED_SECONDS = 10;
        ShotSequenceController2026.GATE_OPEN_DELAY_SECONDS = 0;
        countedCutoff(); timedSwitchAndFallback(); gatePreparation(); autonomousCompletion(); autonomousPreopen();
        rejects("invalid beam debounce fails configuration", () -> {
            ShotSequenceController2026.SHOT_PASS_MIN_BLOCKED_SECONDS = Double.NaN;
            ShotSequenceController2026.validateConfiguration();
        });
        System.out.println("Passed " + checks + " shot pass limit checks.");
    }

    private static void counterNoise() {
        ShotPassCounter2026 c = new ShotPassCounter2026(); c.reset(4, .01, .01);
        c.sample(false, 0); c.sample(false, 20_000_000);
        check("clear beam alone is not a pass", c.getPasses() == 0);
        c.sample(true, 30_000_000); c.sample(false, 35_000_000); c.sample(false, 50_000_000);
        check("short blocked noise rejected", c.getPasses() == 0);
        c.sample(true, 60_000_000); c.sample(true, 80_000_000);
        c.sample(false, 85_000_000); c.sample(true, 90_000_000);
        check("short clear noise rejected", c.getPasses() == 0);
        c.sample(false, 100_000_000); c.sample(false, 100_000_000);
        check("same cached sample never advances debounce", c.getPasses() == 0);
        c.sample(false, 120_000_000); c.sample(false, 140_000_000);
        check("one qualified cycle counts once", c.getPasses() == 1);
        c.sample(true, 150_000_000); c.sample(true, 170_000_000);
        c.sample(false, 1); c.sample(false, 30_000_000);
        check("backwards clock cannot manufacture a pass", c.getPasses() == 1);
        c.reset(4, .01, .01);
        for (int i = 0; i < 20; i++) c.sample(true, i * 20_000_000L);
        check("continuously blocked beam never counts four", c.getPasses() == 0);
    }

    private static ShotSequenceController2026 begin(boolean counted) {
        intake.stopAll(); blocked = false;
        ShotSequenceController2026.USE_SHOT_PASS_LIMIT = counted;
        ShotSequenceController2026 shots = new ShotSequenceController2026(); shots.reset();
        shots.update(true, new IntakeWithSensorsSubsystem2026.ShotFeedPowers(.4, .5, .3));
        return shots;
    }

    private static void countedCutoff() throws Exception {
        ShotSequenceController2026 shots = begin(true);
        ShooterSubsystem2026.INSTANCE.spinUp(3100);
        sample(false);
        for (int n = 1; n <= 3; n++) {
            pulse(); shots.update(true);
            check("feed continues before fourth pass", shots.isActive() && power[2] == .3);
            close("gate stays open before fourth pass", IntakeWithSensorsSubsystem2026.GATE_OPEN_POSITION, gate);
            check("count reflects distinct passes", shots.getDetectedShotPasses() == n);
        }
        // A live boolean edit applies to the next volley, never midway through this one.
        ShotSequenceController2026.USE_SHOT_PASS_LIMIT = false;
        pulse();
        close("fourth pass closes gate before sequence update", IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION, gate);
        check("fourth pass stops all feed motors immediately", velocity[0] == 0 && velocity[1] == 0
                && velocity[2] == 0 && intake.getAppliedFeederPower() == 0);
        shots.update(true);
        check("four passes complete volley", !shots.isActive() && shots.completedThisUpdate()
                && shots.getEndReason().equals("SHOT_PASS_LIMIT_COMPLETE"));
        check("boost cleared but flywheel continues", !shots.isBoostActive() && ShooterSubsystem2026.INSTANCE.isEnabled());
        shots.update(true); sample(true);
        check("held trigger cannot restart completed volley", !shots.isActive() && shots.getSequenceCount() == 1);
        close("completed gate stays closed", IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION, gate);
        shots.update(false); shots.update(true);
        check("new volley snapshots timed mode and resets count", shots.isActive()
                && !shots.isActiveShotPassLimitEnabled() && shots.getDetectedShotPasses() == 0);
        shots.cancel();
    }

    private static void timedSwitchAndFallback() throws Exception {
        ShotSequenceController2026 shots = begin(false);
        ShotSequenceController2026.USE_SHOT_PASS_LIMIT = true;
        for (int n = 0; n < 5; n++) pulse();
        shots.update(true);
        check("old timed mode ignores beam passes despite live edit", shots.isActive() && shots.getDetectedShotPasses() == 0);
        expire(shots); sample(false);
        check("timed mode retains timer completion", shots.getEndReason().equals("FEED_TIMER_COMPLETE"));
        close("timer closes gate", IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION, gate);
        for (boolean stuck : new boolean[]{false, true}) {
            shots = begin(true);
            for (int n = 0; n < 20; n++) sample(stuck);
            expire(shots);
            check("missing/stuck beam falls back to timer", shots.getEndReason().equals("FEED_TIMER_COMPLETE")
                    && shots.getDetectedShotPasses() == 0);
        }
    }

    private static void gatePreparation() throws Exception {
        ShotSequenceController2026.GATE_OPEN_DELAY_SECONDS = 1;
        ShotSequenceController2026 shots = begin(true);
        for (int n = 0; n < 4; n++) pulse();
        check("gate preparation motion is not counted", intake.getDetectedShotPasses() == 0 && shots.isWaitingForGate());
        put(intake, "shotGateCommandNanos", System.nanoTime() - 2_000_000_000L);
        shots.update(true); pulse(); shots.update(true);
        check("counting starts only in feed phase", shots.getDetectedShotPasses() == 1);
        shots.cancel(); sample(false);
        close("cancel closes gate", IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION, gate);
        ShotSequenceController2026.GATE_OPEN_DELAY_SECONDS = 0;
    }

    private static void autonomousCompletion() throws Exception {
        ShotSequenceController2026 shots = begin(true); shots.cancel(); shots.reset();
        AutonomousShooterRpm2026 rpm = new AutonomousShooterRpm2026(); rpm.reset(3100, true);
        rpm.start(3100, false, null, true);
        AutonomousShotCoordinator2026 coordinator = new AutonomousShotCoordinator2026(shots, rpm, new RobotLogging2026());
        int[] completions = {0};
        Command command = coordinator.shoot(0, () -> completions[0]++); command.start();
        for (int n = 0; n < 12; n++) { if (!command.isDone()) command.update(); shots.update(); coordinator.update(); }
        for (int n = 0; n < 4; n++) pulse();
        shots.update(); coordinator.update(); coordinator.update();
        check("autonomous count completion runs callback once", completions[0] == 1 && !shots.isActive());
        ShotTuningRecorder2026 recorder = new ShotTuningRecorder2026(new java.io.File("unused-shot-pass-test"));
        recorder.stage(new ShotTuningRecorder2026.Sample(1, 1, 10, 10, 0, 50, 58, 60, 3100,
                .4, .5, .3, 3100, 12.5, 4, 1, .1));
        recorder.finishVolley(1, "SHOT_PASS_LIMIT_COMPLETE");
        check("count-completed tuning volley is eligible for capture", recorder.getStatus().contains("ready"));
        recorder.close();
    }

    private static void sample(boolean value) throws Exception {
        blocked = value; sampleTime += 20_000_000L; outputs.invoke(intake, sampleTime);
    }
    private static void autonomousPreopen() throws Exception {
        ShotSequenceController2026 shots = new ShotSequenceController2026(); shots.reset();
        intake.intakeForward();
        shots.prepareAutonomousGate(true); shots.update(); sample(false);
        close("autonomous preopen commands actual open position", IntakeWithSensorsSubsystem2026.GATE_OPEN_POSITION, gate);
        check("preopen stops every feed motor even if collection was selected",
                velocity[0] == 0 && velocity[1] == 0 && velocity[2] == 0
                && !intake.isFeedingToShooter() && !shots.isActive());
        long firstCommand = intake.getShotGateCommandNanos();
        shots.update(); sample(false);
        check("idle updates preserve actual open timestamp", firstCommand != 0 && intake.getShotGateCommandNanos() == firstCommand);
        shots.cancel(); sample(false);
        close("cancel closes preopened gate", IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION, gate);
        intake.stopIntake();
        ShotSequenceController2026.GATE_OPEN_DELAY_SECONDS = .1;
        shots.reset(); shots.update(true); sample(false);
        check("normal trigger still waits for its gate preparation", shots.isWaitingForGate());
        shots.cancel();
    }
    private static void pulse() throws Exception { sample(true); sample(true); sample(false); sample(false); }
    private static void expire(ShotSequenceController2026 shots) throws Exception {
        put(shots, "feedStartNanos", System.nanoTime() - 11_000_000_000L); shots.update(true);
    }
    private static void install() throws Exception {
        String[] fields = {"intakeMotor", "transferMotor", "feederMotor"};
        for (int i = 0; i < fields.length; i++) {
            final int index = i;
            put(intake, fields[i], Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class}, (p,m,a) -> {
                if (m.getName().equals("setPower")) { power[index] = (double)a[0]; return null; }
                if (m.getName().equals("setVelocity")) { velocity[index] = (double)a[0]; return null; }
                throw new AssertionError(m.getName());
            }));
        }
        for (String field : new String[]{"ballAtShooterBeam", "ballInMiddleHighBeam", "ballInMiddleLowBeam", "ballAtIntakeEntryBeam"}) {
            final boolean top = field.equals("ballAtShooterBeam");
            put(intake, field, Proxy.newProxyInstance(DigitalChannel.class.getClassLoader(), new Class<?>[]{DigitalChannel.class},
                    (p,m,a) -> { if (m.getName().equals("getState")) return !(top && blocked); throw new AssertionError(m.getName()); }));
        }
        put(intake, "shooterGate", Proxy.newProxyInstance(Servo.class.getClassLoader(), new Class<?>[]{Servo.class},
                (p,m,a) -> { if (m.getName().equals("setPosition")) { gate = (double)a[0]; return null; } throw new AssertionError(m.getName()); }));
        outputs = intake.getClass().getDeclaredMethod("applyOutputs", long.class); outputs.setAccessible(true);
        sampleTime = System.nanoTime();
    }
    private static void put(Object o, String name, Object value) throws Exception {
        Field field = o.getClass().getDeclaredField(name); field.setAccessible(true); field.set(o, value);
    }
    private static void rejects(String label, Runnable action) {
        try { action.run(); throw new AssertionError(label); } catch (IllegalArgumentException expected) { checks++; }
    }
    private static void close(String label, double expected, double actual) { check(label, Math.abs(expected-actual) < 1e-9); }
    private static void check(String label, boolean passed) { checks++; if (!passed) throw new AssertionError(label); }
}

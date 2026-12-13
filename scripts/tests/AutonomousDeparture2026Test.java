import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import com.qualcomm.robotcore.hardware.*;
import com.pedropathing.geometry.Pose;
import dev.nextftc.core.commands.Command;
import org.firstinspires.ftc.teamcode.logging.RobotLogging2026;
import org.firstinspires.ftc.teamcode.subsystems.*;

/** Exercise the production command entry point and asynchronous feed completion. */
public final class AutonomousDeparture2026Test {
    private static int checks;
    private static final ShotSequenceController2026 shots = new ShotSequenceController2026();
    private static final AutonomousShooterRpm2026 rpm = new AutonomousShooterRpm2026();
    private static final AutonomousShotCoordinator2026 coordinator =
            new AutonomousShotCoordinator2026(shots, rpm, new RobotLogging2026());
    private static final ShooterSubsystem2026 shooter = ShooterSubsystem2026.INSTANCE;

    public static void main(String[] args) throws Exception {
        installIntakeHardware();
        shots.reset();
        rpm.reset(3100, true);
        rpm.start(3100, false, null, true);
        preopenAndReadiness();
        int[] completions = {0};
        Command first = coordinator.shoot(.8, () -> {
            rpm.finishFirstVolley();
            completions[0]++;
        });
        first.start();
        pump(first);
        check("first volley starts normally", shots.isActive() && shots.getSequenceCount() == 1);
        check("departure waits for actual gate command", shots.isWaitingForGate() && shots.getFeedStartNanos()==0);
        Field request=ShotSequenceController2026.class.getDeclaredField("sequenceStartNanos");
        request.setAccessible(true);request.setLong(shots,System.nanoTime()-2_000_000_000L);
        pump(first);
        check("request time cannot release path during gate preparation",!first.isDone());
        beginFeed(first);
        check("gate preparation produces a distinct feed start",shots.getFeedStartNanos()>shots.getSequenceStartNanos());
        elapsed(.79); pump(first);
        check("departure not yet released", !first.isDone());
        elapsed(.81); pump(first);
        check("departure releases while feeding continues", first.isDone() && shots.isActive());
        check("feed output retained", IntakeWithSensorsSubsystem2026.INSTANCE.isFeedingToShooter());
        check("completion callback waits", completions[0] == 0);
        rpm.update(true, new Pose(0, 100, 0));
        check("moving pose cannot change volley RPM", shooter.getTargetFlywheelRpm() == 3100);
        rpm.start(3300, false, null);
        check("later fixed command is deferred", shooter.getTargetFlywheelRpm() == 3100);
        Command second = coordinator.shoot(.8);
        second.start(); pump(second);
        check("next shot waits for active feed", shots.getSequenceCount() == 1);
        elapsed(1.21); shots.update(); coordinator.update();
        check("completion runs once", completions[0] == 1);
        coordinator.update();
        check("completion never repeats", completions[0] == 1);
        rpm.update(false, null);
        check("deferred fixed RPM applies after feeding", shooter.getTargetFlywheelRpm() == 3300);
        pump(second);
        check("second shot starts after completion", shots.getSequenceCount() == 2 && shots.isActive());
        coordinator.cancel();
        check("Stop closes feed", !shots.isActive()
                && !IntakeWithSensorsSubsystem2026.INSTANCE.isFeedingToShooter());

        rpm.start(3100, false, null, true);
        Command longWait = coordinator.shoot(1.5, () -> completions[0]++);
        longWait.start(); pump(longWait);
        beginFeed(longWait);
        elapsed(1.3); pump(longWait);
        check("feed can complete before departure", !shots.isActive() && !longWait.isDone());
        check("callback follows feed completion", completions[0] == 2);
        elapsed(1.6); pump(longWait);
        check("longer per-shot delay honored", longWait.isDone());

        Command cancelled = coordinator.shoot(.8, () -> completions[0]++);
        cancelled.start(); pump(cancelled);
        check("cancelled test is still waiting for gate",shots.isWaitingForGate());
        coordinator.cancel(); coordinator.update();
        check("cancel never runs successful completion callback", completions[0] == 2);
        pump(cancelled);
        check("cancellation before feed cannot strand departure",cancelled.isDone());

        double originalFeed=ShotSequenceController2026.FEED_SECONDS;
        ShotSequenceController2026.FEED_SECONDS=0;
        Command zero=coordinator.shoot(.8);
        zero.start();pump(zero);
        check("zero-duration feed cannot strand departure",zero.isDone() && !shots.isActive());
        ShotSequenceController2026.FEED_SECONDS=originalFeed;
        Pose beforeMove = new Pose(54, 10, 0);
        Pose afterMove = new Pose(54, 30, 0);
        rpm.start(3100, true, beforeMove);
        double held = shooter.getTargetFlywheelRpm();
        rpm.holdVolleyRpm(); rpm.update(true, afterMove);
        check("regression held through movement", shooter.getTargetFlywheelRpm() == held);
        rpm.releaseVolleyRpm(); rpm.update(true, afterMove);
        check("regression resumes at current pose", shooter.getTargetFlywheelRpm() != held
                && shooter.getTargetFlywheelRpm() == rpm.selectedRpm(true, afterMove));
        shooter.stop(); rpm.update(true, new Pose(0, 100, 0));
        check("stopped shooter stays stopped", !shooter.isEnabled());

        for (double bad : new double[]{-1, Double.NaN, Double.POSITIVE_INFINITY}) {
            boolean failed = false;
            try { coordinator.shoot(bad); } catch (IllegalArgumentException expected) { failed = true; }
            check("invalid departure rejected", failed);
        }
        farHelpChecks();
        System.out.println("Passed " + checks + " autonomous departure/feed integration checks.");
    }

    private static void preopenAndReadiness() throws Exception {
        coordinator.prepareGateDuringInit();
        shots.update();
        check("Init preopens without feeding or starting a volley", shots.getPhase().equals("AUTON_GATE_PREOPEN")
                && !shots.isActive() && shots.getSequenceCount() == 0
                && !IntakeWithSensorsSubsystem2026.INSTANCE.isFeedingToShooter());
        Field gate = IntakeWithSensorsSubsystem2026.class.getDeclaredField("shotGateCommandNanos");
        gate.setAccessible(true);
        long preopened = System.nanoTime() - 200_000_000L;
        gate.setLong(IntakeWithSensorsSubsystem2026.INSTANCE, preopened);
        boolean[] ready = {false}; int[] begun = {0}, accepted = {0};
        Command shot = coordinator.shoot(.8, () -> {}, () -> ready[0], () -> begun[0]++, () -> accepted[0]++);
        shot.start();
        check("not-ready turret cannot request a volley", !shots.isActive() && begun[0] == 1 && accepted[0] == 0);
        shots.update();
        check("readiness wait preserves earlier gate command", gate.getLong(IntakeWithSensorsSubsystem2026.INSTANCE) == preopened);
        ready[0] = true;
        shot.update();
        check("one ready update starts feeding without another gate delay", shots.isActive()
                && !shots.isWaitingForGate() && shots.getFeedStartNanos() != 0 && accepted[0] == 1);
        check("logged gate timestamp is the actual earlier command", shots.getGateOpenCommandNanos() == preopened);
        shot.update();
        check("readiness and request callbacks run once", begun[0] == 1 && accepted[0] == 1 && shots.getSequenceCount() == 1);
        shot.stop(true);
        check("interrupting shot closes preopen and feed", !shots.isActive()
                && !IntakeWithSensorsSubsystem2026.INSTANCE.isPreparingShotGate()
                && !IntakeWithSensorsSubsystem2026.INSTANCE.isFeedingToShooter());

        coordinator.setGatePreparationAllowed(true);
        coordinator.updateGatePreparation(0, 0, 0); shots.update();
        check("stationary arrival preopens", IntakeWithSensorsSubsystem2026.INSTANCE.isPreparingShotGate());
        gate.setLong(IntakeWithSensorsSubsystem2026.INSTANCE, preopened);
        coordinator.updateGatePreparation(3, 0, 0); shots.update();
        IntakeWithSensorsSubsystem2026.INSTANCE.periodic(); // Actual close command invalidates the continuous-open timestamp.
        check("moving closes gate and invalidates earlier timestamp", !IntakeWithSensorsSubsystem2026.INSTANCE.isPreparingShotGate()
                && gate.getLong(IntakeWithSensorsSubsystem2026.INSTANCE) == 0);
        coordinator.updateGatePreparation(0, 0, 11);
        check("rotation also prevents preopening", !IntakeWithSensorsSubsystem2026.INSTANCE.isPreparingShotGate());
        coordinator.updateGatePreparation(Double.NaN, 0, 0);
        check("invalid velocity cannot preopen", !IntakeWithSensorsSubsystem2026.INSTANCE.isPreparingShotGate());
        coordinator.updateGatePreparation(0, 0, 0);
        coordinator.setGatePreparationAllowed(false); shots.update();
        check("collection and driving disarm preopen", !IntakeWithSensorsSubsystem2026.INSTANCE.isPreparingShotGate());

        coordinator.prepareGateDuringInit();
        boolean[] blocked = {false};
        Command waiting = coordinator.shoot(.8, () -> {}, () -> blocked[0], () -> {}, () -> {});
        waiting.start(); waiting.stop(true); blocked[0] = true; waiting.update();
        check("cancelled readiness wait cannot fire later", !shots.isActive()
                && !IntakeWithSensorsSubsystem2026.INSTANCE.isPreparingShotGate());
        coordinator.cancel(); shots.reset();
    }

    private static void farHelpChecks() throws Exception {
        coordinator.cancel();
        final HiveVisionSubsystem2026.FarHelpObservation[] observation = {
                HiveVisionSubsystem2026.FarHelpObservation.NOT_UP};
        final double[] elapsed = {20};
        Command waiting = coordinator.farHelpShot(coordinator.shoot(.75), () -> elapsed[0]);
        put(waiting, "observation", (java.util.function.Supplier<HiveVisionSubsystem2026.FarHelpObservation>)() -> observation[0]);
        IntakeWithSensorsSubsystem2026.INSTANCE.setBallCount(4);
        waiting.start();
        check("healthy no-tag help cannot feed", !shots.isActive() && !waiting.isDone());
        check("help wait preserves collected balls", IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount() == 4);
        put(waiting, "startedNanos", System.nanoTime()-1_100_000_000L);
        waiting.update();
        check("DOWN/no-tag help times out without shooting", waiting.isDone() && !shots.isActive());
        check("skipping help preserves inventory", IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount() == 4);

        boolean[] ready = {false};
        waiting = coordinator.farHelpShot(coordinator.shoot(.75, () -> {}, () -> ready[0], () -> {}, () -> {}), () -> elapsed[0]);
        put(waiting, "observation", (java.util.function.Supplier<HiveVisionSubsystem2026.FarHelpObservation>)() -> observation[0]);
        observation[0] = HiveVisionSubsystem2026.FarHelpObservation.UP;
        waiting.start();
        check("help still requires turret readiness", !shots.isActive());
        observation[0] = HiveVisionSubsystem2026.FarHelpObservation.NOT_UP;
        ready[0] = true;
        waiting.update();
        check("lost UP while aiming cannot authorize a later shot", !shots.isActive());
        observation[0] = HiveVisionSubsystem2026.FarHelpObservation.UP;
        waiting.update();
        check("UP can release help early", shots.isActive());
        waiting.stop(true);
        check("cancel help closes feed", !shots.isActive());

        observation[0] = HiveVisionSubsystem2026.FarHelpObservation.UNAVAILABLE;
        waiting = coordinator.farHelpShot(coordinator.shoot(.75), () -> elapsed[0]);
        put(waiting, "observation", (java.util.function.Supplier<HiveVisionSubsystem2026.FarHelpObservation>)() -> observation[0]);
        waiting.start();
        check("broken-camera fallback requests help shot", shots.isActive());
        waiting.stop(true);

        elapsed[0] = AutonomousShotCoordinator2026.FAR_HELP_LATEST_SHOT_SECONDS;
        waiting = coordinator.farHelpShot(coordinator.shoot(.75), () -> elapsed[0]);
        put(waiting, "observation", (java.util.function.Supplier<HiveVisionSubsystem2026.FarHelpObservation>)() -> observation[0]);
        waiting.start();
        check("parking cutoff overrides unavailable-camera fallback", waiting.isDone() && !shots.isActive());
        elapsed[0] = 20;
        observation[0] = HiveVisionSubsystem2026.FarHelpObservation.NOT_UP;
        waiting = coordinator.farHelpShot(coordinator.shoot(.75), () -> elapsed[0]);
        put(waiting, "observation", (java.util.function.Supplier<HiveVisionSubsystem2026.FarHelpObservation>)() -> observation[0]);
        waiting.start(); waiting.stop(true);
        observation[0] = HiveVisionSubsystem2026.FarHelpObservation.UP;
        waiting.update();
        check("cancelled help cannot shoot later", !shots.isActive());
    }

    private static void put(Object target, String name, Object value) throws Exception {
        Field field = target.getClass().getDeclaredField(name);
        field.setAccessible(true);
        field.set(target, value);
    }

    private static void installIntakeHardware() throws Exception {
        IntakeWithSensorsSubsystem2026 intake=IntakeWithSensorsSubsystem2026.INSTANCE;
        for(String n:new String[]{"intakeMotor","transferMotor","feederMotor"}) {
            Field f=IntakeWithSensorsSubsystem2026.class.getDeclaredField(n);f.setAccessible(true);
            f.set(intake,Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),new Class<?>[]{DcMotorEx.class},(p,m,a)->{
                if(m.getName().equals("setPower")||m.getName().equals("setVelocity"))return null;
                throw new AssertionError(m.getName());}));
        }
        for(String n:new String[]{"ballAtShooterBeam","ballInMiddleHighBeam","ballInMiddleLowBeam","ballAtIntakeEntryBeam"}) {
            Field f=IntakeWithSensorsSubsystem2026.class.getDeclaredField(n);f.setAccessible(true);
            f.set(intake,Proxy.newProxyInstance(DigitalChannel.class.getClassLoader(),new Class<?>[]{DigitalChannel.class},(p,m,a)->{
                if(m.getName().equals("getState"))return true;throw new AssertionError(m.getName());}));
        }
        Field gate=IntakeWithSensorsSubsystem2026.class.getDeclaredField("shooterGate");gate.setAccessible(true);
        final double[] position={0};gate.set(intake,Proxy.newProxyInstance(Servo.class.getClassLoader(),new Class<?>[]{Servo.class},(p,m,a)->{
            if(m.getName().equals("setPosition")){position[0]=(Double)a[0];return null;}
            if(m.getName().equals("getPosition"))return position[0];throw new AssertionError(m.getName());}));
    }

    private static void pump(Command command) {
        for (int i=0; i<12 && !command.isDone(); i++) {
            IntakeWithSensorsSubsystem2026.INSTANCE.periodic(); // Match the real subsystem output cycle.
            shots.update();
            coordinator.update();
            command.update();
        }
    }

    private static void elapsed(double seconds) throws Exception {
        Field start = ShotSequenceController2026.class.getDeclaredField("feedStartNanos");
        start.setAccessible(true);
        start.setLong(shots, System.nanoTime() - (long)(seconds * 1e9));
    }

    private static void beginFeed(Command command) throws Exception {
        Field gate=IntakeWithSensorsSubsystem2026.class.getDeclaredField("shotGateCommandNanos");
        gate.setAccessible(true);
        gate.setLong(IntakeWithSensorsSubsystem2026.INSTANCE,System.nanoTime()-200_000_000L);
        pump(command);
        check("feed starts after actual gate-open delay",!shots.isWaitingForGate()
                && IntakeWithSensorsSubsystem2026.INSTANCE.isFeedingToShooter());
    }

    private static void check(String name, boolean pass) {
        checks++;
        if (!pass) throw new AssertionError(name);
    }
}


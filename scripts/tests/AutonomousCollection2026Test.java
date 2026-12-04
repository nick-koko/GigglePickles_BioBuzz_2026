import java.util.ArrayList;
import java.util.List;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.groups.SequentialGroup;
import org.firstinspires.ftc.teamcode.subsystems.IntakeWithSensorsSubsystem2026;

/** Real NextFTC command groups: a late fourth ball must cancel waits and both garden retry legs. */
public final class AutonomousCollection2026Test {
    private static int checks;
    private static final IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;

    public static void main(String[] args) {
        for (int phase = 0; phase < 5; phase++) fourthBallDuring(phase);
        alreadyFull();
        incompleteCollection();
        cancelled();
        timeoutThenLateFourth();
        requirements();
        System.out.println("Passed " + checks + " autonomous full-load collection checks.");
    }

    private static void fourthBallDuring(int phase) {
        intake.setBallCount(3);
        Fixture f = new Fixture();
        for (int i = 0; i < f.phases.length; i++) f.phases[i].done = i != phase;
        f.parent.start();
        pumpUntilStarted(f.parent, f.phases[phase]);
        check("three balls keep pickup running in phase " + phase, !f.collection.isDone());
        // Count changes at the same boundary where the old command would start the next leg.
        f.phases[phase].done = true;
        intake.setBallCount(4);
        f.parent.update();
        pumpUntilStarted(f.parent, f.shooting);
        check("four balls finish collection in phase " + phase, f.collection.isDone());
        check("active pickup command interrupted in phase " + phase, f.phases[phase].interrupted);
        for (int i = phase + 1; i < f.phases.length; i++)
            check("remaining retry/wait never starts: phase " + phase + " child " + i, f.phases[i].starts == 0);
        check("old path explicitly broken before shooting path", f.events.indexOf("break") < f.events.indexOf("shoot"));
        check("next shooting path takes control", "shoot".equals(f.activePath));
        check("full-exit callback runs once", f.fullExits == 1);
        f.collection.update();f.collection.stop(false);
        check("completion cannot repeat callback", f.fullExits == 1);
        check("collection does not clear inventory", intake.getBallCount() == 4);
    }

    private static void alreadyFull() {
        intake.setBallCount(4);Fixture f = new Fixture();
        f.parent.start();pumpUntilStarted(f.parent, f.shooting);
        check("already full skips approach", f.phases[0].starts == 0);
        check("already full skips all collection commands", f.phases[4].starts == 0);
        check("already full clears an older held path", f.fullExits == 1);
    }

    private static void incompleteCollection() {
        intake.setBallCount(3);Fixture f = new Fixture();
        for (Probe p : f.phases) p.done = true;
        f.parent.start();pumpUntilStarted(f.parent, f.shooting);
        for (Probe p : f.phases) {
            check("incomplete load still executes " + p.name, p.starts == 1);
            check("normal end is not interrupted: " + p.name, p.stops == 1 && !p.interrupted);
        }
        check("incomplete attempt can still move on after bounded routine", f.collection.isDone());
        check("timeout completion is not reported as full", f.fullExits == 0);
        check("partial load is not invented", intake.getBallCount() == 3);
    }

    private static void cancelled() {
        intake.setBallCount(3);Fixture f = new Fixture();
        f.phases[0].done = f.phases[1].done = true;
        f.parent.start();pumpUntilStarted(f.parent, f.phases[2]);
        f.parent.stop(true);
        check("Stop cancels backup", f.phases[2].interrupted);
        check("Stop never starts return or shooting", f.phases[3].starts == 0 && f.shooting.starts == 0);
        check("Stop is not a full-load exit", f.fullExits == 0);
        intake.setBallCount(4);f.collection.update();
        check("a stopped wrapper cannot restart or call cleanup later", f.fullExits == 0);
    }

    private static void timeoutThenLateFourth() {
        intake.setBallCount(3);Fixture f = new Fixture();
        Probe approach = new Probe("timed approach", true, f);
        Probe wait = new Probe("post-timeout wait", false, f);
        Command collection = intake.collectUntilFull(new SequentialGroup(approach.endAfter(0), wait), () -> {
            f.fullExits++;f.activePath = null;
        });
        collection.start();pumpUntilStarted(collection, wait);
        check("timed-out path can remain active during collection wait", "timed approach".equals(f.activePath));
        intake.setBallCount(4);collection.update();
        check("four balls end wait after an approach timeout", collection.isDone() && wait.interrupted);
        check("callback clears follower even when path child already ended", f.activePath == null && f.fullExits == 1);
    }

    private static void requirements() {
        intake.setBallCount(3);Fixture f = new Fixture();Object resource = new Object();
        Probe child = new Probe("resource", true, f);child.requires(resource);child.setInterruptible(false);
        Command wrapper = intake.collectUntilFull(child, () -> {});
        check("command resource ownership forwarded", wrapper.getRequirements().contains(resource));
        check("interruptibility policy forwarded", !wrapper.getInterruptible());
    }

    private static void pumpUntilStarted(Command command, Probe probe) {
        for (int i=0;i<40 && probe.starts==0 && !command.isDone();i++) command.update();
        check("reached " + probe.name, probe.starts == 1);
    }

    private static final class Fixture {
        final List<String> events = new ArrayList<>();
        String activePath;
        int fullExits;
        final Probe[] phases = {new Probe("approach", true, this), new Probe("initial wait", false, this),
                new Probe("backup", true, this), new Probe("return", true, this), new Probe("retry wait", false, this)};
        final Probe shooting = new Probe("shoot", true, this);
        final Command collection = intake.collectUntilFull(new SequentialGroup(phases[0], phases[1],
                new IfElseCommand(() -> intake.getBallCount() < 4,
                        new SequentialGroup(phases[2], phases[3], phases[4]))), () -> {
                    fullExits++;activePath = null;events.add("break");
                });
        final Command parent = new SequentialGroup(collection, shooting);
    }

    private static final class Probe extends Command {
        final String name;
        final boolean driving;
        final Fixture fixture;
        int starts, stops;
        boolean done, interrupted;
        Probe(String name, boolean driving, Fixture fixture) { this.name=name;this.driving=driving;this.fixture=fixture; }
        @Override public void start() {
            starts++;fixture.events.add(name);
            if(driving)fixture.activePath=name;
        }
        @Override public boolean isDone() {return done;}
        @Override public void stop(boolean interrupted) {
            stops++;this.interrupted=interrupted;
            // Like FollowPath: normal completion can retain an end hold; interruption stops it.
            if(interrupted&&driving)fixture.activePath=null;
        }
    }
    private static void check(String label, boolean condition) {
        checks++;
        if(!condition)throw new AssertionError(label);
    }
}

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.subsystems.IntakeWithSensorsSubsystem2026;

/** Production counting, capacity and teleop input checks with timed beam samples. */
public final class IntakeCounting2026Test {
    private static final IntakeWithSensorsSubsystem2026 intake=IntakeWithSensorsSubsystem2026.INSTANCE;
    private static final double[] commands=new double[3];
    private static int mask, reads, checks;
    private static double gate;
    private static Method apply;

    public static void main(String[] args) throws Exception {
        apply=intake.getClass().getDeclaredMethod("applyOutputs",long.class);apply.setAccessible(true);
        for (int port=0;port<3;port++) {
            final int index=port;
            DcMotorEx motor=fake(DcMotorEx.class,(name,values)->{
                if (name.equals("setPower") || name.equals("setVelocity")) { commands[index]=(double)values[0];return null; }
                if (name.equals("getPower")) return commands[index];
                throw new AssertionError("Unexpected motor call "+name);
            });
            put(new String[]{"intakeMotor","transferMotor","feederMotor"}[port],motor);
        }
        String[] names={"ballAtShooterBeam","ballInMiddleHighBeam","ballInMiddleLowBeam","ballAtIntakeEntryBeam"};
        for (int bit=0;bit<4;bit++) {
            final int b=bit;
            put(names[bit],fake(DigitalChannel.class,(name,values)->{
                if (name.equals("getState")) { reads++;return (mask & (1<<b))==0; }
                throw new AssertionError("Unexpected beam call "+name);
            }));
        }
        put("shooterGate",fake(Servo.class,(name,values)->{
            if (name.equals("setPosition")) {gate=(double)values[0];return null;}
            if (name.equals("getPosition")) return gate;
            throw new AssertionError("Unexpected gate call "+name);
        }));
        check("configured collection speeds",IntakeWithSensorsSubsystem2026.INTAKE_FORWARD_RPM==4000
                && IntakeWithSensorsSubsystem2026.TRANSFER_FORWARD_RPM==1500
                && IntakeWithSensorsSubsystem2026.INTAKE_REVERSE_RPM==3000
                && IntakeWithSensorsSubsystem2026.TRANSFER_REVERSE_RPM==700);
        phantomSecondLog29();
        freshSecondNeedsArrivalEvidence();
        matchFourReplay(false);
        matchFourReplay(true);
        independentConfirmationAndHoles();
        firstBallOverlapCannotRecoverExtraBalls();
        firstBallMiddleHighBlip();
        middleHighRearmRequiresContinuousClear();
        noInventedRepeatedCounts();
        releaseAndStopPriority();
        feedReverseAndDiagnostics();
        recoveryCanBeDisabled();
        longerConfirmationIsRespected();
        independentFeederControl();
        recoveryDiagnostics();
        reverseReconciliation();
        lowerEdgeQualification();
        latchedTopLowerStack();
        tuningVolley58Replay();
        intakeOnlyTeleopOuttake();
        invalidConfiguration();
        System.out.println("Passed "+checks+" beam counting/controller-2 intake checks, including the Match 4 transition replay.");
    }

    private static void freshSecondNeedsArrivalEvidence() throws Exception {
        reset(0,0);intake.intakeForward();sample(0,0);sample(.1,8);sample(.15,0);sample(.3,3);
        sample(.4,1);sample(.46,1);sample(.5,3);
        check("short upper bounce cannot rearm another ball",intake.getBallCount()==1);
        sample(.6,11);sample(.66,3);sample(.8,3);
        check("separate arrival can qualify actual second",intake.getBallCount()==2);
        reset(0,0);intake.intakeForward();sample(0,0);sample(.1,0);sample(.2,1);
        check("direct first-ball observation seeds a missed entry",intake.getIncomingBallEvidenceCount()==1);
        sample(.4,9);sample(.45,1);sample(.6,3);
        check("missed first entry does not suppress genuine second",intake.getBallCount()==2);
    }

    private static void phantomSecondLog29() throws Exception {
        reset(0,0);intake.intakeForward();
        sample(15.0,0);sample(15.5,0);sample(16.080,8);sample(16.121,4);sample(16.170,0);sample(16.211,2);sample(16.355,3);sample(16.582,3);
        check("first entry plus long upper overlap stays one",intake.getBallCount()==1);
        sample(16.652,11);sample(16.697,7);sample(16.737,7);sample(16.778,3);
        check("second arrival does not also become a third ball",intake.getBallCount()==2);
        sample(23.50,11);sample(23.55,15);sample(23.70,15);sample(24,15);
        check("three arrivals spanning four beams remain three",intake.getBallCount()==3);
        check("qualified incoming evidence matches three",intake.getIncomingBallEvidenceCount()==3);
        sample(24.1,7);sample(24.2,15);sample(24.35,15);
        check("distinct fourth arrival fills stack",intake.getBallCount()==4);
    }

    private static void matchFourReplay(boolean recovery) throws Exception {
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=false; // Isolate legacy sustained-recovery comparison.
        reset(1,1);intake.intakeForward();
        IntakeWithSensorsSubsystem2026.ENABLE_SUSTAINED_BEAM_RECOVERY=recovery;
        sample(29.815862,1);sample(30.2,1); // Original one-shot post-reset resync has finished.
        sample(32.260520,9);
        sample(32.329680,5);
        sample(32.497999,13);
        sample(32.569903,7);
        check("recorded middle-high edge reaches two",intake.getBallCount()==2);
        check("transfer stops at two",commands[1]==0 && commands[0]>0);
        sample(32.597886,15);
        sample(32.631,15);sample(32.665,15);
        check("full pattern is not accepted before confirmation",intake.getBallCount()==2);
        sample(32.698,15);
        check("same beams reproduce old undercount or recover full stack",intake.getBallCount()==(recovery?4:2));
        check("new recovery stops intake, legacy case stays on",(commands[0]==0)==recovery);
        check("transfer remains stopped",commands[1]==0);
        int recovered=intake.getBallCountRecoveryEvents();
        sample(33.554755,7);sample(33.590424,15);sample(34,15);sample(35.5,15);
        check("entry hole never lowers count",intake.getBallCount()==(recovery?4:2));
        check("held beams do not repeat recovery",intake.getBallCountRecoveryEvents()==recovered);
        if (recovery) {
            check("recovery diagnostics retain from/to/mask",intake.getLastRecoveryFrom()==2
                    && intake.getLastRecoveryTo()==4 && intake.getLastRecoveryBeamMask()==15);
        }
        intake.setFeedingToShooter(true);sample(35.552090,15);
        check("feeding clears tracked occupancy despite still-blocked beams",intake.getBallCount()==0);
        sample(35.591976,15);sample(35.719387,10);sample(36.268067,0);
        check("no counting during commanded feed",intake.getBallCount()==0);
        check("shoot feeding power unchanged",commands[0]==IntakeWithSensorsSubsystem2026.SHOOT_INTAKE_POWER && commands[1]==IntakeWithSensorsSubsystem2026.SHOOT_TRANSFER_POWER);
        intake.setFeedingToShooter(false);sample(36.780504,0);
        check("collection resumes after feed",commands[0]>0 && commands[1]>0);
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=true;
    }

    private static void independentConfirmationAndHoles() throws Exception {
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=false; // Isolate independent beam timers.
        reset(1,1);intake.intakeForward();sample(0,1);
        sample(.01,5);sample(.04,7);sample(.08,15);sample(.12,7);sample(.15,7);
        check("entry blips do not reset upper three confirmation",intake.getBallCount()==3);
        check("three balls stop transfer but allow intake",commands[1]==0 && commands[0]>0);
        sample(.20,15);sample(.24,7);sample(.26,15);sample(.37,15);
        check("fourth position waits for its own continuous blockage",intake.getBallCount()==4 && commands[0]==0);
        sample(.40,0);sample(.60,0);
        check("holes cannot remove latched occupancy",intake.getBallCount()==4);
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=true;
    }

    private static void firstBallOverlapCannotRecoverExtraBalls() throws Exception {
        // Reload before clip volley 2: middle-high precedes shooter, and the
        // existing 100 ms recovery used to count two at this point.
        reset(0,0);intake.intakeForward();
        sample(11.964,2);sample(12.193,3);sample(12.285,3);sample(12.310,3);
        check("first ball overlapping upper beams remains one",intake.getBallCount()==1);
        check("overlap does not stop transfer",commands[1]>0);
        sample(12.330,1);sample(12.446,1);
        check("first ball reaching its position retains one",intake.getBallCount()==1);
        sample(13,3);
        check("new middle-high blockage can count second ball",intake.getBallCount()==2 && commands[1]==0);

        // Reloads before clip volleys 4/5: lower ball and upper ball can cover
        // the top three beams while the first is still advancing.
        reset(0,0);intake.intakeForward();
        sample(47.812,2);sample(48.037,6);sample(48.069,7);sample(48.171,7);
        check("overlapping arrival cannot recover from one to three",intake.getBallCount()==1 && commands[1]>0);
        sample(48.3,1);sample(48.5,1);sample(49,7);sample(49.11,7);
        check("recovery resumes for newly arriving stack",intake.getBallCount()==3);
        sample(49.2,15);sample(49.31,15);
        check("fourth ball still stops intake after valid upper arrivals",intake.getBallCount()==4 && commands[0]==0);
    }
    private static void noInventedRepeatedCounts() throws Exception {
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=false; // Stationary-stack bound, no arrival history in fixture.
        reset(0,0);intake.intakeForward();sample(0,0);sample(.01,8);sample(.5,8);
        check("isolated lower beam cannot invent top-down balls",intake.getBallCount()==0);
        sample(.6,1);sample(1,1);sample(10,1);
        check("one stuck upper beam cannot be counted repeatedly",intake.getBallCount()==1);
        sample(11,15);sample(11.11,15);int events=intake.getBallCountRecoveryEvents();
        sample(12,15);sample(20,15);
        check("a persistently blocked full stack is bounded at four",intake.getBallCount()==4 && intake.getBallCountRecoveryEvents()==events);
        int before=reads;
        intake.getCachedBeamMask();intake.getConfirmedBeamStackCount();intake.getBeamBlockedSeconds(3);
        check("logging diagnostics add no beam reads",reads==before);
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=true;
    }

    private static void firstBallMiddleHighBlip() throws Exception {
        // Isolate the historical upper-beam bug; lower-edge filtering has its own current tests.
        double lowerDelay=IntakeWithSensorsSubsystem2026.LOWER_COUNT_EDGE_CONFIRM_SECONDS;
        double fourthDelay=IntakeWithSensorsSubsystem2026.FOURTH_BALL_CONFIRM_SECONDS;
        boolean entryGuard=IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD;
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=false; // Historical raw-edge comparison.
        IntakeWithSensorsSubsystem2026.FOURTH_BALL_CONFIRM_SECONDS=0; // Historical raw-edge comparison only.
        IntakeWithSensorsSubsystem2026.LOWER_COUNT_EDGE_CONFIRM_SECONDS=0;
        for (boolean guard : new boolean[]{false,true}) {
            reset(0,0);intake.intakeForward();
            IntakeWithSensorsSubsystem2026.MIDDLE_HIGH_CLEAR_CONFIRM_SECONDS=guard?.05:0;
            // IMG_1914 volley 1: the first ball briefly uncovers middle-high
            // after blocking the shooter. The old edge path counted it twice.
            sample(1.989621,8);sample(2.071866,4);sample(2.157591,0);
            sample(2.184686,2);sample(2.300026,3);sample(2.317816,1);
            sample(2.339552,3);
            check("recorded 22 ms gap reproduces or prevents false second ball",
                    intake.getBallCount()==(guard?1:2));
            check("transfer continues with guarded first ball",(commands[1]>0)==guard);
            sample(2.358930,1);sample(4.191633,9);
            sample(4.251135,5);sample(5.002242,13);sample(5.099621,13);
            check("recorded lower arrivals cannot advance a phantom stack",
                    intake.getBallCount()==(guard?1:4));
            check("intake stays enabled after rejecting phantom stack",(commands[0]>0)==guard);
        }
        IntakeWithSensorsSubsystem2026.LOWER_COUNT_EDGE_CONFIRM_SECONDS=lowerDelay;
        IntakeWithSensorsSubsystem2026.FOURTH_BALL_CONFIRM_SECONDS=fourthDelay;
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=entryGuard;
    }

    private static void middleHighRearmRequiresContinuousClear() throws Exception {
        reset(0,0);intake.intakeForward();
        sample(0,2);sample(.1,3);sample(.12,1);sample(.142,3);
        sample(.26,3);
        check("sustained recovery cannot bypass rejected middle-high edge",
                intake.getBallCount()==1 && commands[1]>0);
        sample(.3,1);sample(.33,1);sample(.34,3);sample(.5,3);
        check("separate short gaps cannot accumulate rearm time",intake.getBallCount()==1);
        sample(.6,1);sample(.66,1);sample(.7,3);
        check("confirmed clear permits second ball",intake.getBallCount()==2 && commands[1]==0);
        sample(.8,7);sample(.85,7);sample(.9,15);sample(.95,15);sample(1.01,15);
        check("later normal edges still reach four",intake.getBallCount()==4 && commands[0]==0);

        reset(0,0);intake.intakeForward();
        sample(0,2);sample(.1,3);
        intake.setFeedingToShooter(true);sample(.2,3);sample(.8,0);
        intake.setFeedingToShooter(false);sample(.9,0);
        sample(1,2);sample(1.1,3);sample(1.12,1);sample(1.142,3);sample(1.3,3);
        check("next reload applies a fresh first-ball rearm",intake.getBallCount()==1);
    }

    private static void releaseAndStopPriority() throws Exception {
        reset(0,4);
        intake.updateTeleopCollectionInputs(true,true,false,false,false);sample(0,0);
        check("controller-2 press starts forward even when full",intake.isIntakeCapacityOverrideActive() && commands[0]>0);
        check("held A never bypasses transfer capacity",commands[1]==0);
        check("manual collection keeps gate closed",gate==IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION);
        intake.updateTeleopCollectionInputs(false,false,false,false,false);sample(.1,0);
        check("release restores intake capacity stop",commands[0]==0 && !intake.isIntakeCapacityOverrideActive());
        check("release does not change selected forward mode",intake.getIntakeMode()==IntakeWithSensorsSubsystem2026.IntakeMode.FORWARD);
        intake.updateTeleopCollectionInputs(false,true,false,false,false);sample(.2,0);
        check("continued held request can force full intake only",commands[0]>0 && commands[1]==0);
        intake.updateTeleopCollectionInputs(true,true,true,true,true);sample(.3,0);
        check("X wins over A, B and flower input",commands[0]==0 && commands[1]==0
                && !intake.isIntakeCapacityOverrideHeld());
        intake.updateTeleopCollectionInputs(false,true,false,false,false);sample(.4,0);
        check("holding A after X does not restart stopped intake",commands[0]==0 && commands[1]==0);
        intake.updateTeleopCollectionInputs(false,false,false,false,false);sample(.5,0);
        check("releasing A after X cannot start intake",commands[0]==0);
        intake.updateTeleopCollectionInputs(true,true,false,false,false);sample(.6,0);
        check("fresh A press after X starts again",commands[0]>0 && commands[1]==0);
        reset(0,0);
        intake.updateTeleopCollectionInputs(true,true,false,false,false);sample(0,0);
        intake.updateTeleopCollectionInputs(false,false,false,false,false);sample(.1,0);
        check("tap stays in normal collection when below capacity",commands[0]>0 && commands[1]>0);
        reset(0,4);
        intake.updateTeleopCollectionInputs(true,false,false,false,false);sample(0,0);
        check("controller-1 start has no capacity bypass",commands[0]==0 && commands[1]==0);
        intake.stopAll();sample(.1,0);
        check("opmode stop clears override",!intake.isIntakeCapacityOverrideHeld() && commands[0]==0);
    }

    private static void feedReverseAndDiagnostics() throws Exception {
        reset(15,0);intake.intakeForward();
        intake.setFeedingToShooter(true);sample(0,15);sample(1,15);
        check("long feed cannot pre-confirm collection",intake.getBallCount()==0 && intake.getConfirmedBeamStackCount()==0);
        intake.setFeedingToShooter(false);sample(1.1,15);sample(1.15,15);
        check("post-feed stack needs fresh confirmation",intake.getBallCount()==0);
        sample(1.21,15);check("remaining stack recovers after feed",intake.getBallCount()==4);
        intake.updateTeleopCollectionInputs(false,true,false,true,false);sample(1.3,15);
        check("B intake-only outtake wins over held A",commands[0]<0 && commands[1]==0 && commands[2]==0 && !intake.isIntakeCapacityOverrideActive());
        check("reverse closes gate",gate==IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION);
        intake.updateTeleopCollectionInputs(false,true,false,false,false);sample(1.4,15);
        check("B release returns to intake-only override",commands[0]>0 && commands[1]==0);
        intake.updateTeleopCollectionInputs(false,true,false,false,false,true);sample(1.5,15);
        check("GP2 LT requests full intake-only reverse",commands[0]==-1 && commands[1]==0 && commands[2]==0);
        check("full intake reverse logged as power",intake.getAppliedControlMode().equals("POWER") && intake.getAppliedIntakePower()==-1);
        check("full intake reverse blocks feeding and closes gate",intake.isJamReversing() && gate==IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION);
        intake.updateTeleopCollectionInputs(false,true,false,true,false,false);sample(1.6,15);
        check("B retains RPM reverse after LT release",commands[0]<-1 && commands[1]==0 && commands[2]==0 && intake.getAppliedControlMode().equals("VELOCITY"));
        intake.updateTeleopCollectionInputs(false,true,true,false,false,true);sample(1.7,15);
        check("X overrides full intake-only reverse",commands[0]==0 && commands[1]==0 && commands[2]==0);
        intake.updateTeleopCollectionInputs(true,true,false,false,false,false);sample(1.8,15);
        check("LT release restores normal collection control",commands[0]>0 && commands[1]==0 && commands[2]==0);
        reset(15,0);intake.runOnlyIntakeForward();sample(0,15);sample(1,15);
        check("diagnostic motion does not count balls",intake.getBallCount()==0);
    }

    private static void reverseReconciliation() throws Exception {
        reset(15,4);intake.intakeForward();sample(0,15);
        intake.setJamReversing(true);sample(.01,15);sample(.2,0);
        check("reverse does not infer exits from a single clear sample",intake.getBallCount()==4);
        intake.setJamReversing(false);sample(.21,0);sample(.30,0);
        check("release waits for fresh stable beams",intake.getBallCount()==4);
        sample(.32,0);
        check("ejected full load no longer remains phantom four",intake.getBallCount()==0);
        check("reverse reconciliation is explicitly logged",intake.getLastRecoveryReason().equals("POST_REVERSE_STABLE_BEAMS"));
        reset(15,4);intake.intakeForward();sample(0,15);
        intake.setJamReversing(true);sample(.01,3);
        intake.setJamReversing(false);sample(.1,3);sample(.21,3);
        check("short jam reverse rebuilds retained upper load",intake.getBallCount()==2);
        IntakeWithSensorsSubsystem2026.RECONCILE_COUNT_AFTER_REVERSE=false;
        reset(15,4);intake.intakeForward();sample(0,15);
        intake.setJamReversing(true);sample(.01,0);
        intake.setJamReversing(false);sample(.1,0);sample(.3,0);
        check("reverse rollback preserves legacy latching",intake.getBallCount()==4);
        IntakeWithSensorsSubsystem2026.RECONCILE_COUNT_AFTER_REVERSE=true;
    }

    private static void lowerEdgeQualification() throws Exception {
        reset(0,3);intake.intakeForward();sample(0,0);
        sample(.01,8);sample(.03,0);sample(.1,0);
        check("brief entry flash cannot invent fourth ball",intake.getBallCount()==3);
        sample(.2,8);sample(.25,8);
        check("fourth waits longer than the third-ball debounce",intake.getBallCount()==3);
        sample(.31,8);
        check("fresh sustained entry edge can count fourth",intake.getBallCount()==4);
        reset(0,2);intake.intakeForward();sample(0,0);
        sample(.01,4);sample(.03,0);sample(.1,0);
        check("brief lower flash cannot invent third ball",intake.getBallCount()==2);
        sample(.2,4);sample(.25,4);
        check("fresh sustained lower edge can count third",intake.getBallCount()==3);
    }

    private static void recoveryCanBeDisabled() throws Exception {
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=false; // Isolate recovery enable/disable, not arrival evidence.
        reset(1,1);intake.intakeForward();sample(0,1);sample(.3,1);
        IntakeWithSensorsSubsystem2026.ENABLE_SUSTAINED_BEAM_RECOVERY=false;
        sample(1,5);sample(1.1,7);sample(1.2,15);sample(2,15);
        check("disabled recovery retains edge-only undercount",intake.getBallCount()==2);
        IntakeWithSensorsSubsystem2026.ENABLE_SUSTAINED_BEAM_RECOVERY=true;
        sample(2.1,15);check("enabling recovery reconciles already-held beams",intake.getBallCount()==4);
        IntakeWithSensorsSubsystem2026.ENABLE_ENTRY_EVIDENCE_GUARD=true;
    }

    private static void invalidConfiguration() {
        IntakeWithSensorsSubsystem2026.SUSTAINED_BEAM_CONFIRM_SECONDS=Double.NaN;
        boolean failed=false;
        try { IntakeWithSensorsSubsystem2026.validateConfiguration(); } catch (IllegalArgumentException e) { failed=true; }
        check("invalid confirmation setting fails clearly at validation",failed);
        IntakeWithSensorsSubsystem2026.SUSTAINED_BEAM_CONFIRM_SECONDS=.1;
        IntakeWithSensorsSubsystem2026.MIDDLE_HIGH_CLEAR_CONFIRM_SECONDS=Double.NaN;
        failed=false;
        try { IntakeWithSensorsSubsystem2026.validateConfiguration(); } catch (IllegalArgumentException e) { failed=true; }
        check("invalid middle-high rearm fails at Init validation",failed);
        IntakeWithSensorsSubsystem2026.MIDDLE_HIGH_CLEAR_CONFIRM_SECONDS=.05;
        IntakeWithSensorsSubsystem2026.FEEDER_STOP_DELAY_MS=-1;
        failed=false;
        try { IntakeWithSensorsSubsystem2026.validateConfiguration(); } catch (IllegalArgumentException e) { failed=true; }
        check("negative feeder delay rejected at Init",failed);
        IntakeWithSensorsSubsystem2026.FEEDER_STOP_DELAY_MS=0;
        IntakeWithSensorsSubsystem2026.FEEDER_DIRECTION=null;
        failed=false;
        try { IntakeWithSensorsSubsystem2026.validateConfiguration(); } catch (IllegalArgumentException e) { failed=true; }
        check("missing feeder direction rejected at Init",failed);
        IntakeWithSensorsSubsystem2026.FEEDER_DIRECTION=com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;
    }

    private static void independentFeederControl() throws Exception {
        double originalFeederRpm=IntakeWithSensorsSubsystem2026.FEEDER_FORWARD_RPM;
        double originalFeederPower=IntakeWithSensorsSubsystem2026.SHOOT_FEEDER_POWER;
        check("configured feeder direction is valid",IntakeWithSensorsSubsystem2026.FEEDER_DIRECTION!=null);
        reset(0,0);intake.intakeForward();sample(0,0);
        check("empty collection runs all three stages",commands[0]>0 && commands[1]>0 && commands[2]==originalFeederRpm*28.0/60);
        sample(.01,1);
        check("top detection stops only feeder immediately by default",commands[2]==0 && commands[1]>0 && commands[0]>0);
        sample(.03,0);sample(.12,0);
        check("top beam holes do not restart feeder",commands[2]==0 && intake.isFeederStoppedForBeam());
        sample(.20,3);
        check("middle-high position still independently stops transfer",commands[1]==0 && commands[2]==0 && commands[0]>0);
        intake.setFeedingToShooter(true);sample(.21,3);
        check("shooting bypasses both beam stops",commands[0]==IntakeWithSensorsSubsystem2026.SHOOT_INTAKE_POWER && commands[1]==IntakeWithSensorsSubsystem2026.SHOOT_TRANSFER_POWER && commands[2]==originalFeederPower);
        check("shooting opens gate and resets seating latch",gate==IntakeWithSensorsSubsystem2026.GATE_OPEN_POSITION
                && !intake.isFeederBeamLatched());
        intake.setFeedingToShooter(false);sample(.3,0);
        check("new empty collection restarts feeder",commands[2]>0 && !intake.isFeederStoppedForBeam());

        IntakeWithSensorsSubsystem2026.FEEDER_STOP_DELAY_MS=100;
        reset(0,0);intake.intakeForward();sample(0,0);sample(.01,1);
        check("configured delay allows seating after first top detection",commands[2]>0 && !intake.isFeederStoppedForBeam());
        sample(.04,0);sample(.109,0);
        check("hole does not reset or prematurely finish delay",commands[2]>0);
        sample(.11,0);
        check("feeder stops at configured elapsed delay through beam holes",commands[2]==0 && intake.isFeederStoppedForBeam());
        check("active delay and elapsed time exposed",intake.getActiveFeederStopDelayMs()==100 && intake.getFeederSeatElapsedMs()==100);
        IntakeWithSensorsSubsystem2026.FEEDER_STOP_DELAY_MS=500;
        sample(.12,0);
        check("live delay edit cannot restart an already seated ball",commands[2]==0 && intake.getActiveFeederStopDelayMs()==100);
        intake.stopIntake();sample(.13,0);
        check("stop halts all three stages",commands[0]==0 && commands[1]==0 && commands[2]==0);
        intake.intakeForward();sample(.14,0);
        check("resuming collection retains seated-ball latch",commands[2]==0);

        IntakeWithSensorsSubsystem2026.FEEDER_STOP_DELAY_MS=0;
        intake.setJamReversing(true);sample(.15,1);
        check("normal jam reverse reverses all three",commands[0]<0 && commands[1]<0 && commands[2]==-700*28.0/60);
        check("reverse clears seating latch and closes gate",!intake.isFeederBeamLatched()
                && gate==IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION);
        intake.setJamReversing(false);sample(.16,1);
        check("blocked top stops feeder again after reverse release",commands[2]==0);
        reset(15,4);intake.updateTeleopCollectionInputs(true,true,false,false,false);sample(0,15);
        check("controller-2 A override remains intake only",commands[0]>0 && commands[1]==0 && commands[2]==0);
        intake.updateTeleopCollectionInputs(false,true,true,true,false);sample(.01,15);
        check("X wins over override and reverse for all three stages",commands[0]==0 && commands[1]==0 && commands[2]==0);

        reset(0,0);intake.intakeForward();
        IntakeWithSensorsSubsystem2026.FEEDER_FORWARD_RPM=2000;
        sample(0,0);
        check("feeder collection speed is independently tunable",commands[2]==2000*28.0/60 && commands[1]==1500*28.0/60);
        IntakeWithSensorsSubsystem2026.SHOOT_FEEDER_POWER=.65;
        intake.setFeedingToShooter(true);sample(.01,15);
        check("feeder shooting power is independently tunable",commands[2]==.65 && commands[1]==IntakeWithSensorsSubsystem2026.SHOOT_TRANSFER_POWER);
        IntakeWithSensorsSubsystem2026.FEEDER_FORWARD_RPM=originalFeederRpm;
        IntakeWithSensorsSubsystem2026.SHOOT_FEEDER_POWER=originalFeederPower;
        intake.runOnlyFeederForward();sample(.02,15);
        check("feeder-only diagnostic bypasses beam stop",commands[2]>0 && commands[0]==0 && commands[1]==0);
        intake.runOnlyTransferForward();sample(.03,15);
        check("transfer-only diagnostic stops feeder",commands[1]>0 && commands[2]==0 && commands[0]==0);
        intake.runOnlyIntakeReverse();sample(.04,15);
        check("intake-only nectar reverse leaves other stages stopped",commands[0]<0 && commands[1]==0 && commands[2]==0);
        intake.stopAll();
        check("opmode Stop directly zeros all three motor commands",commands[0]==0 && commands[1]==0 && commands[2]==0);
    }

    private static void longerConfirmationIsRespected() throws Exception {
        reset(15,0);intake.intakeForward();
        IntakeWithSensorsSubsystem2026.SUSTAINED_BEAM_CONFIRM_SECONDS=.5;
        sample(0,15);sample(.3,15);
        check("legacy resync cannot bypass the new configured delay",intake.getBallCount()==0);
        sample(.51,15);check("longer confirmed stack eventually recovers",intake.getBallCount()==4);
        IntakeWithSensorsSubsystem2026.SUSTAINED_BEAM_CONFIRM_SECONDS=.1;
    }

    private static void recoveryDiagnostics() throws Exception {
        reset(0,0);intake.intakeForward();
        sample(0,2);sample(.1,3);sample(.21,3);
        check("recovery wait reason exposed",intake.getRecoveryDecision().equals("WAITING_UPPER_OVERLAP_TIMER"));
        check("first-ball rearm state exposed",!intake.isMiddleHighEdgeArmed() && intake.getMiddleHighClearSeconds()==0);
        sample(.31,3);
        check("timed-overlap recovery reason retained",intake.getLastRecoveryReason().equals("UPPER_OVERLAP_TIMER")
                && intake.getBallCount()==2 && intake.getRecoveryDecision().equals("RECOVERED"));
        int before=reads;
        check("overlap timer comes from cached sample",Math.abs(intake.getUpperOverlapSeconds()-.21)<1e-8);
        intake.getMiddleHighClearSeconds();intake.isMiddleHighEdgeArmed();intake.getRecoveryDecision();
        check("new counting diagnostics add no hardware reads",reads==before);
        intake.setPreparingShotGate(true);sample(.32,3);
        check("gate preparation logs counting suspension",intake.getRecoveryDecision().equals("GATE_PREPARATION"));
        intake.setPreparingShotGate(false);
    }

    private static void intakeOnlyTeleopOuttake() throws Exception {
        reset(15,4);intake.intakeForward();sample(0,15);
        intake.updateTeleopCollectionInputs(false,false,false,true,false);sample(.01,15);
        check("TeleOp B reverses only intake",commands[0]<0&&commands[1]==0&&commands[2]==0);
        check("intake-only outtake keeps gate closed",gate==IntakeWithSensorsSubsystem2026.GATE_CLOSED_POSITION);
        sample(.10,6);intake.updateTeleopCollectionInputs(false,false,false,false,false);
        sample(.11,6);sample(.25,6);
        check("intake-only release preserves upper stack and removes entry",intake.getBallCount()==3);
        intake.updateTeleopCollectionInputs(false,false,false,true,false);sample(.3,6);
        intake.updateTeleopCollectionInputs(false,false,true,true,false);sample(.31,6);
        check("X overrides held outtake",commands[0]==0&&commands[1]==0&&commands[2]==0);
    }

    private static void tuningVolley58Replay() throws Exception {
        // Dec7 log28: top beam cleared after the first arrival while lower three held blocked.
        reset(0,0);intake.intakeForward();
        sample(1136.031,8);sample(1136.134,4);sample(1136.165,0);sample(1136.195,2);
        sample(1136.359,11);sample(1136.393,5);sample(1136.464,3);sample(1136.509,2);
        sample(1136.628,0);sample(1136.662,2);sample(1137.126,6);sample(1137.4,6);
        check("recorded lower pair repairs count despite missing top",intake.getBallCount()==3);
        sample(1137.672,2);sample(1137.728,6);sample(1137.786,14);sample(1138.1,14);
        sample(1138.680,6);sample(1138.713,14);sample(1138.780,6);sample(1138.822,14);sample(1139.1,14);
        check("recorded late full stack recovers four before RT",intake.getBallCount()==4);
        check("recorded stack capacity stops intake",commands[0]==0);
    }

    private static void latchedTopLowerStack() throws Exception {
        reset(1,1);intake.intakeForward();put("middleHighEdgeArmed",false);
        sample(0,1);sample(.03,14);sample(.15,14);
        check("lower stack waits for sustained evidence",intake.getBallCount()==1);
        sample(.25,14);
        check("three lower beams plus latched top recover full stack",intake.getBallCount()==4);
        check("latched-top recovery stops collection",commands[0]==0 && commands[1]==0);
        check("recovery has distinct reason",intake.getLastRecoveryReason().equals("LATCHED_TOP_LOWER_STACK"));
        reset(1,1);intake.intakeForward();put("middleHighEdgeArmed",false);sample(0,1);sample(.03,2);sample(.50,2);
        check("isolated overlapping middle-high cannot invent a stack",intake.getBallCount()==1);
        sample(.55,6);sample(.80,6);
        check("latched top and two sustained lower positions recover three",intake.getBallCount()==3);
        sample(.85,14);sample(.91,6);sample(1,6);
        check("brief fourth-position flash does not latch four",intake.getBallCount()==3);
        sample(1.1,14);sample(1.22,14);
        check("sustained new fourth position qualifies",intake.getBallCount()==4);
        intake.setFeedingToShooter(true);sample(1.3,14);sample(1.7,14);
        check("stack recovery cannot count during feeding",intake.getBallCount()==0);
        intake.setFeedingToShooter(false);
    }

    private static void reset(int beams,int count) {
        mask=beams;intake.stopAll();intake.setBallCount(count);
        IntakeWithSensorsSubsystem2026.ENABLE_SUSTAINED_BEAM_RECOVERY=true;
    }
    private static void sample(double t,int beams) throws Exception {
        mask=beams;apply.invoke(intake,1_000_000_000L+Math.round(t*1e9));
    }
    private interface Calls { Object call(String method,Object[] args); }
    @SuppressWarnings("unchecked")
    private static <T>T fake(Class<T> type,Calls calls) {
        return (T)Proxy.newProxyInstance(type.getClassLoader(),new Class<?>[]{type},
                (p,m,a)->calls.call(m.getName(),a));
    }
    private static void put(String name,Object value) throws Exception {
        Field f=intake.getClass().getDeclaredField(name);f.setAccessible(true);f.set(intake,value);
    }
    private static void check(String label,boolean condition) { checks++;if(!condition)throw new AssertionError(label); }
}

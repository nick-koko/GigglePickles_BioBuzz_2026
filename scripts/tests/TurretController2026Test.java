import org.firstinspires.ftc.teamcode.util.TurretController2026;
import org.firstinspires.ftc.teamcode.util.TurretController2026.Config;
import org.firstinspires.ftc.teamcode.util.TurretController2026.Mode;
import org.firstinspires.ftc.teamcode.util.TurretController2026.State;

/** Standalone JVM tests with passive sensors and a servo-command recorder. */
public final class TurretController2026Test {
    private static int checks;

    public static void main(String[] args) throws Exception {
        disabledAndFixed();
        calibrationAndPreload();
        startupAnalogValidation();
        handoffWhileMoving();
        handoffTransientReadings();
        invalidHandoffs();
        initResetAndStop();
        aimingAndLimits();
        chassisReachAssistance();
        calibrationFailures();
        encoderFallback();
        benchCalibrationFallback();
        benchRebuildCalibration();
        benchFullFeedback();
        cachedDiagnostics();
        integralCorrection();
        negativeAngleAssist();
        settledErrorAssist();
        feedbackSmoothing();
        System.out.println("Passed " + checks + " turret controller checks.");
    }

    private static void feedbackSmoothing() {
        Config c=new Config();c.outerKp=.43;c.feedbackSmoothingEnabled=true;
        FakeHardware h=new FakeHardware(c);
        TurretController2026 t=new TurretController2026(Mode.TRACKING,c,h,0);
        t.start(0,false);for(int i=1;i<=21;i++)t.update(i*.1);
        t.setTarget(20);t.update(2.15);
        check("first feedback step is bounded",Math.abs(t.getAppliedFeedbackTrimDegrees())<=2.000001);
        double previous=t.getAppliedFeedbackTrimDegrees();
        h.angle=10;t.update(2.2);
        check("velocity damping opposes positive motion",t.getFeedbackDampingDegrees()<0);
        check("damping contribution is capped",Math.abs(t.getFeedbackDampingDegrees())<=2);
        h.angle=24;t.update(2.25);
        check("feedback reversal is smoothed",Math.abs(t.getAppliedFeedbackTrimDegrees()-previous)<=4.000001);
        h.angle=20;for(int i=1;i<=100;i++)t.update(2.25+i*.05);
        near("damping vanishes when stationary",0,t.getFeedbackDampingDegrees(),1e-8);
        near("stationary correction retains only quantized position error",c.outerKp*(t.getTarget()-t.getMeasuredAngle()),t.getAppliedFeedbackTrimDegrees(),1e-8);
        h.angle=17;for(int i=1;i<=30;i++)t.update(7.25+i*.05);
        near("steady proportional accuracy is preserved",1.29,t.getAppliedFeedbackTrimDegrees(),.01);
        c.feedbackSmoothingEnabled=false;h.angle=10;t.update(8.8);
        near("rollback restores direct proportional correction",4.3,t.getAppliedFeedbackTrimDegrees(),.02);
        close("rollback clears damping",0,t.getFeedbackDampingDegrees());
        Config a=new Config();a.outerKp=.43;a.feedbackSmoothingEnabled=true;
        FakeHardware ah=new FakeHardware(a);TurretController2026 at=calibrated(a,ah);
        at.setTarget(20);at.update(2.15);
        near("autonomous does not opt into new smoothing",8,at.getAppliedFeedbackTrimDegrees(),1e-8);
        c.feedbackTrimRate=Double.NaN;
        boolean rejected=false;try{c.validateFeedbackSmoothing();}catch(IllegalArgumentException expected){rejected=true;}
        check("invalid smoothing config fails Init validation",rejected);
    }

    private static void benchFullFeedback() throws Exception {
        java.lang.reflect.Method update = org.firstinspires.ftc.teamcode.pedroPathing.TurretBenchTeleOp2026.class
                .getDeclaredMethod("updateBenchFeedback",TurretController2026.class,boolean.class,double.class,double.class,double.class);
        update.setAccessible(true);
        Config c=new Config();c.benchControlsEnabled=true;c.outerKp=.43;c.outerKi=.15;c.settledAssistEnabled=true;
        FakeHardware h=new FakeHardware(c);
        TurretController2026 t=new TurretController2026(Mode.TRACKING,c,h,0);
        t.update(.01);check("bench feedback zero captured",t.captureBenchZero());t.startBench(.02);
        check("servo-only bench cannot enable full feedback",!(Boolean)update.invoke(null,t,true,0.,0.,0.));
        t.setBenchEncoderTrim(true);
        check("stationary bench enables full feedback",(Boolean)update.invoke(null,t,true,0.,0.,0.));
        h.angle=-3;
        for(int i=1;i<=50;i++)t.update(.02+i*.02);
        check("bench integral now accumulates",t.getIntegralTrimDegrees()>.1);
        check("bench settled assist now contributes",t.getSettledAssistDegrees()>0);
        for(double[] sample:new double[][]{{.11,0,0},{0,Double.NaN,0},{0,0,Double.NaN},{0,0,3.01}})
            check("bench blocks moving or invalid context",!(Boolean)update.invoke(null,t,true,sample[0],sample[1],sample[2]));
        check("field tracking bench excludes stationary trial",!(Boolean)update.invoke(null,t,false,0.,0.,0.));
        for(int i=1;i<=5;i++)t.update(1.02+i*.1);
        close("blocked bench clears integral",0,t.getIntegralTrimDegrees());
        close("blocked bench clears settled assist",0,t.getSettledAssistDegrees());
        t.setBenchEncoderTrim(false);
        check("trim off blocks bench feedback",!(Boolean)update.invoke(null,t,true,0.,0.,0.));
    }

    private static void disabledAndFixed() {
        Config c = new Config();
        TurretController2026 off = new TurretController2026(Mode.CHASSIS_ONLY, c, null, 0);
        off.start(0, false);
        off.update(1);
        check("old robot needs no turret hardware", off.getState() == State.DISABLED);
        check("old robot shooting unchanged", off.canShoot(0));

        c.fixedAngle = 30;
        FakeHardware h = new FakeHardware(c);
        h.encodersForbidden = true;
        TurretController2026 fixed = new TurretController2026(Mode.FIXED, c, h, 0);
        fixed.update(1);
        check("fixed Init does not write", h.writes == 0);
        fixed.start(2, false);
        check("fixed Play commands both servos", h.writes == 1);
        close("fixed left preload", .5 - 31.0 / 355, h.left);
        close("fixed right preload", .5 - 29.0 / 355, h.right);
        check("fixed hold settles before feed", !fixed.canShoot(3));
        check("fixed hold permits feed after settle", fixed.canShoot(4));
        close("fixed chassis aim accounts for turret bearing", 30, fixed.getFixedRobotRelativeHeading());
        c.fixedAngle = 60;
        fixed.update(4.02);
        check("live fixed angle changes servo hold", h.left < .5 - 31.0 / 355);
        check("live fixed adjustment blocks feeding", !fixed.canShoot(4.02));
    }

    private static void calibrationAndPreload() {
        Config c = new Config();
        close("new gear ratio is derived", 20.48, c.countsPerDegree());
        FakeHardware h = new FakeHardware(c);
        TurretController2026 t = new TurretController2026(Mode.TRACKING, c, h, 0);
        t.update(.5);
        t.update(1);
        check("practice Init is passive", h.writes == 0);
        check("practice cannot feed before Play", !t.canShoot(1));
        t.start(1, false);
        close("startup retains left preload", .5 - 1.0 / 355, h.left);
        close("startup retains right preload", .5 + 1.0 / 355, h.right);
        check("startup cannot feed while centering", !t.canShoot(1));
        t.update(1.1);
        t.update(1.2);
        t.update(3.1);
        t.update(3.18);
        t.update(3.28);
        check("practice calibration completes", t.isCalibrated());
        check("practice enables feed after calibration", t.canShoot(3.28));
        close("nominal servo zero", 0, t.getServoOffset());

        Config shifted = new Config();
        FakeHardware hs = new FakeHardware(shifted);
        hs.angle = 6;
        TurretController2026 ts = calibrated(shifted, hs);
        close("known centering learns servo offset", 6, ts.getServoOffset());
        close("analog sets physical angle", 6, ts.getMeasuredAngle());
        check("calibration does not reset counts", hs.ticks() != 0);
        close("absolute sector uses physical range, not circular distance", 50,
                TurretController2026.resolveAbsolute(90, 0, 1.8, 1, 0, -130, 130));
        close("absolute negative direction supported", -50,
                TurretController2026.resolveAbsolute(90, 0, 1.8, -1, 0, -130, 130));
        close("center phase unwrap", -0.2,
                TurretController2026.resolveAbsolute(359.64, 0, 1.8, 1, 0, -130, 130));

        Config moving = new Config();
        FakeHardware hm = new FakeHardware(moving);
        hm.angle = 60;
        TurretController2026 tm = new TurretController2026(Mode.TRACKING, moving, hm, 0);
        tm.start(0, false);
        tm.update(.1);
        hm.angle = 0;
        tm.update(2.0);
        check("moving center is not accepted", !tm.isCalibrated());
        tm.update(2.02);
        tm.update(2.04);
        tm.update(2.06);
        check("center requires an analog stability window", !tm.isCalibrated());
        tm.update(2.20);
        check("settled center is accepted", tm.isCalibrated());
        close("sweep samples do not bias center calibration", 0, tm.getServoOffset());
    }

    private static void handoffWhileMoving() {
        Config c = new Config();
        FakeHardware h = new FakeHardware(c);
        h.angle = 6;
        TurretController2026 auto = calibrated(c, h);
        h.angle = 40;
        // A cached reference remains usable while the turret coasts after the last sampled loop.
        TurretController2026.Snapshot snapshot = auto.snapshot();
        check("valid autonomous snapshot", snapshot != null);
        near("snapshot preserves last coherent sample", 6, snapshot.measuredAngle, .05);
        h.angle = 45;
        TurretController2026 tele = new TurretController2026(Mode.TRACKING, new Config(), h, 3);
        int before = h.writes;
        check("restore accepts coasting turret", tele.restore(snapshot));
        check("handoff verification is initially pending",tele.isHandoffPending() && !tele.isCalibrated());
        h.angle = 50;
        tele.update(3.1);
        tele.update(3.18);
        near("coasting included during Init", 50, tele.getMeasuredAngle(), .05);
        check("restored Init still cannot write", h.writes == before);
        check("restored Init still cannot feed", !tele.canShoot(3.1));
        close("motion is not learned as servo zero", 6, tele.getServoOffset());
        close("last left command preserved in Init", snapshot.leftPosition, tele.getLeftPosition());
        close("last right command preserved in Init", snapshot.rightPosition, tele.getRightPosition());
        tele.start(3.2, false);
        check("valid handoff skips recentering", tele.getState() == State.READY);
        check("valid handoff ready at Play", tele.canShoot(3.2));
        tele.update(3.22);
        check("restored controller begins writing after Play", h.writes > before);
        near("restored target starts at actual angle", 50, tele.getTarget(), .05);
        check("restored telemetry source", tele.isRestoredFromAutonomous());
    }

    private static void invalidHandoffs() {
        Config c = new Config();
        FakeHardware h = new FakeHardware(c);
        TurretController2026 auto = calibrated(c, h);
        h.angle = 40;
        TurretController2026.Snapshot snapshot = auto.snapshot();
        h.origin = -h.ticks(); // Hub counter reset, mechanism unchanged.
        TurretController2026 tele = new TurretController2026(Mode.TRACKING, new Config(), h, 3);
        int before = h.writes;
        check("eligible handoff queued for passive checking", tele.restore(snapshot));
        check("reset count is not trusted provisionally", !tele.isCalibrated());
        tele.update(3.1);
        check("invalid handoff still passive in Init", h.writes == before);
        tele.start(3.2, false);
        check("invalid handoff automatically recovers on Play", tele.getState() == State.CENTERING);

        h.origin = 0;
        h.angle = 0;
        Config changed = new Config();
        changed.encoderRatio = 4.8;
        TurretController2026 wrongRatio = new TurretController2026(Mode.TRACKING, changed, h, 4);
        check("changed calibration cannot reuse handoff", !wrongRatio.restore(snapshot));
        TurretController2026 noAuto = new TurretController2026(Mode.TRACKING, c, h, 4);
        check("missing handoff is normal recovery case", !noAuto.restore(null));
    }

    private static void initResetAndStop() {
        Config c = new Config();
        FakeHardware h = new FakeHardware(c);
        TurretController2026 auto = calibrated(c, h);
        h.angle = 40;
        TurretController2026.Snapshot snapshot = auto.snapshot();
        TurretController2026 tele = new TurretController2026(Mode.TRACKING, c, h, 3);
        check("reference initially valid", tele.restore(snapshot));
        tele.update(3.08);tele.update(3.16);
        check("reference confirmed passively",tele.isCalibrated() && !tele.isHandoffPending());
        h.origin = -h.ticks();
        int before = h.writes;
        tele.update(3.2);
        check("one bad Init sample does not discard reference",tele.isCalibrated() && tele.isHandoffPending());
        tele.update(3.28);tele.update(3.36);
        check("reset during Init invalidates calibration", !tele.isCalibrated());
        check("reset during Init never moves turret", h.writes == before);
        tele.start(3.4, false);
        check("reset during Init recovered after Play", tele.getState() == State.CENTERING);
        before = h.writes;
        tele.stop();
        tele.update(3.5);
        tele.update(7);
        check("Stop blocks all later servo writes", h.writes == before);
        check("Stop blocks feed", !tele.canShoot(7));
    }

    private static void aimingAndLimits() {
        Config c = new Config();
        FakeHardware h = new FakeHardware(c);
        TurretController2026 t = calibrated(c, h);
        t.aim(90, 30);
        close("field bearing minus robot heading", 60, t.getTarget());
        t.aim(-170, 170);
        close("field wrap is shortest direction", 20, t.getTarget());
        t.aim(180, 0);
        check("unreachable direction identified", !t.isTargetReachable());
        check("unreachable direction respects limits", Math.abs(t.getTarget()) <= 130);
        t.setTarget(130);
        t.update(2.12);
        check("command rate and trim prevent full sweep in one loop", h.left > .4);
        for (int i = 1; i <= 50; i++) t.update(2.12 + .02 * i);
        check("servo endpoint clipping", h.left >= .5 - 130.0 / 355);

        Config rear = new Config();
        rear.frontOffset = 180;
        FakeHardware hr = new FakeHardware(rear);
        TurretController2026 tr = calibrated(rear, hr);
        tr.aim(180, 0);
        close("rear zero mapping", 0, tr.getTarget());
        TurretController2026 fixedRear = new TurretController2026(Mode.FIXED, rear, hr, 0);
        close("rear fixed chassis aim offset", -180, fixedRear.getFixedRobotRelativeHeading());
    }

    private static void chassisReachAssistance() {
        Config rear = new Config(); rear.frontOffset = 180; rear.minAngle = -90; rear.maxAngle = 90;
        FakeHardware hardware = new FakeHardware(rear);
        TurretController2026 turret = calibrated(rear, hardware);
        close("reachable rear target needs no chassis turn", 0, turret.nearestReachableChassisHeading(180, 0, 5));
        close("front target needs 95 degrees rather than a full reversal", -95,
                turret.nearestReachableChassisHeading(0, 0, 5));
        close("travel edge receives five-degree interior margin", -5,
                turret.nearestReachableChassisHeading(90, 0, 5));
        int writes = hardware.writes;
        double originalTarget = turret.getTarget();
        hardware.encodersForbidden = true;
        for (double sign : new double[]{-1, 1}) {
            rear.robotRelativeSign = sign;
            for (double offset : new double[]{0, 180}) {
                rear.frontOffset = offset;
                for (double heading = -179; heading < 180; heading += 30) {
                    for (double bearing = -180; bearing < 180; bearing += 15) {
                        double next = turret.nearestReachableChassisHeading(bearing, heading, 5);
                        double mechanical = sign * wrapped(bearing - next) + offset;
                        boolean inside = false;
                        for (int k = -2; k <= 2; k++)
                            inside |= mechanical + 360 * k >= -85 - 1e-8 && mechanical + 360 * k <= 85 + 1e-8;
                        check("assisted heading leaves target inside margin", inside);
                        check("assisted heading remains geometrically reachable", turret.isBearingReachable(bearing, next));
                        double currentMechanical = sign * wrapped(bearing - heading) + offset;
                        boolean currentlyInside = false;
                        for (int k = -2; k <= 2; k++)
                            currentlyInside |= currentMechanical + 360 * k >= -85 && currentMechanical + 360 * k <= 85;
                        if (currentlyInside) close("already reachable does not recenter chassis", heading, next);
                        else {
                            double shortest = Math.min(Math.abs(wrapped(currentMechanical + 85)),
                                    Math.abs(wrapped(currentMechanical - 85)));
                            check("turn is shortest except endpoint hysteresis", Math.abs(wrapped(next - heading))
                                    <= shortest + rear.unreachableSwitchHysteresis + 1e-8);
                        }
                    }
                }
            }
        }
        check("geometry assist performs no servo writes", writes == hardware.writes);
        close("geometry assist never changes turret target", originalTarget, turret.getTarget());
        check("invalid pose has no chassis goal", Double.isNaN(turret.nearestReachableChassisHeading(Double.NaN, 0, 5)));
        boolean rejected = false;
        try { turret.nearestReachableChassisHeading(0, 0, 90); }
        catch (IllegalArgumentException expected) { rejected = true; }
        check("invalid margin rejected", rejected);
    }

    private static double wrapped(double degrees) { return ((degrees + 180) % 360 + 360) % 360 - 180; }

    private static void calibrationFailures() {
        Config c = new Config();
        FakeHardware h = new FakeHardware(c);
        h.angle = 70;
        TurretController2026 t = calibrated(c, h);
        check("wrong center phase faults instead of guessing", t.getState() == State.FAULT);
        check("fault blocks feeding", !t.canShoot(3));
        check("fault cannot publish a handoff", t.snapshot() == null);
        int writesAtFault = h.writes;
        h.angle = 10;
        t.update(3);
        close("phase stays live in fault", 18, t.getRawDegrees());
        check("reading phase in fault preserves latch and outputs",
                t.getState() == State.FAULT && h.writes == writesAtFault);

        Config reversed = new Config();
        reversed.centerAngle = 5;
        reversed.absoluteOffset = -20;
        reversed.absoluteSign = -1;
        TurretController2026 reversedTurret = new TurretController2026(
                Mode.TRACKING, reversed, new FakeHardware(reversed), 0);
        close("expected init phase includes center, offset, sign, gearing and wrap",
                315, reversedTurret.getExpectedCenterPhase());

        h = new FakeHardware(c);
        h.badVoltage = true;
        t = new TurretController2026(Mode.TRACKING, c, h, 0);
        t.start(0, false);
        t.update(7);
        check("missing analog input times out", t.getState() == State.FAULT);

        Config invalid = new Config();
        invalid.encoderRatio = 0;
        t = new TurretController2026(Mode.TRACKING, invalid, h, 0);
        t.start(0, false);
        check("invalid geometry faults before output", t.getState() == State.FAULT);

        Config live = new Config();
        h = new FakeHardware(live);
        t = new TurretController2026(Mode.TRACKING, live, h, 0);
        live.rateLimit = Double.NaN;
        t.start(1, false);
        check("bad live setting at Play stays faulted", t.getState() == State.FAULT);
        check("bad live setting at Play cannot write", h.writes == 0);
    }

    private static void encoderFallback() {
        Config c = new Config();
        FakeHardware h = new FakeHardware(c);
        TurretController2026 t = calibrated(c, h);
        // Correct phase wrapping on a real sweep must not trigger fallback.
        for (int i = 1; i <= 100; i++) {
            h.angle = 120 * Math.sin(i * .1);
            t.setTarget(h.angle);
            t.update(2.1 + i * .03);
        }
        check("healthy sweeps and wraps retain quadrature", !t.isServoOnlyFallback());
        h.origin += (int) Math.round(12 * c.countsPerDegree());
        t.update(5.2);
        t.update(5.3);
        check("short disagreement does not latch", !t.isServoOnlyFallback());
        h.origin = 0;
        t.update(5.31);
        h.origin += (int) Math.round(12 * c.countsPerDegree());
        t.update(5.4);
        t.update(5.66);
        check("persistent drift enables servo fallback", t.isServoOnlyFallback());
        check("fallback continues tracking state", t.getState() == State.READY);
        check("fallback permits driver firing", t.canShoot(5.66));
        check("fallback does not assert measured position", Double.isNaN(t.getMeasuredAngle()));
        check("fallback does not assert settled", !t.isAimReady());
        check("degraded reference not handed to teleop", t.snapshot() == null);
        h.origin = 0;
        t.aim(50, 0);
        for (int i = 1; i <= 50; i++) t.update(5.66 + i * .03);
        close("fallback follows new bearing without outer trim", .5 - 51.0 / 355, h.left);
        check("fallback remains latched after sensors agree", t.isServoOnlyFallback());
        t.aim(-50, 0);
        for (int i = 1; i <= 50; i++) t.update(7.16 + i * .03);
        close("fallback can turn to opposite side", .5 + 49.0 / 355, h.left);
        t.aim(180, 0);
        for (int i = 1; i <= 50; i++) t.update(8.66 + i * .03);
        check("fallback keeps servo limits", Math.abs((.5-h.left)*355) <= 130);
        int writes = h.writes;
        t.stop();
        t.update(11);
        check("Stop still prevents fallback writes", writes == h.writes);

        h = new FakeHardware(c);
        t = calibrated(c, h);
        h.origin = 100000;
        t.update(2.12);
        check("out of range count immediately falls back", t.isServoOnlyFallback());
        h = new FakeHardware(c);
        t = calibrated(c, h);
        h.badVoltage = true;
        t.update(2.2);
        t.update(2.46);
        check("invalid analog uses servo fallback after debounce", t.isServoOnlyFallback());
        c.encoderFallbackEnabled = false;
        h = new FakeHardware(c);
        t = calibrated(c, h);
        h.origin = 100000;
        t.update(2.12);
        check("disabled fallback preserves old fault behavior", t.getState() == State.FAULT);
    }

    private static void benchCalibrationFallback() {
        Config c = new Config();
        c.allowStartupServoFallback = true;
        c.servoZeroOffset = -3;
        FakeHardware h = new FakeHardware(c);
        h.angle = 70;
        TurretController2026 t = new TurretController2026(Mode.TRACKING, c, h, 0);
        t.update(.5);
        check("bench Init stays passive despite wrong phase", h.writes == 0);
        t.start(1, false);
        for(int i=1;i<=21;i++)t.update(1+i*.1);
        check("bench wrong phase permits servo-only sweeping", t.getState() == State.READY
                && t.isServoOnlyFallback() && t.canShoot(3.1));
        check("bench fallback does not claim encoder calibration", !t.isCalibrated()
                && Double.isNaN(t.getMeasuredAngle()) && t.snapshot() == null);
        close("bench fallback uses configured servo zero", -3, t.getServoOffset());
        t.setTarget(120);
        for (int i=1; i<=10; i++) t.update(3.1+i*.05);
        close("positive bench sweep continues with bad encoders", 120, t.getCommandedAngle());
        close("positive bench servo command", .5-(120-(-3)+1)/355.0, h.left);
        t.setTarget(-120);
        for (int i=1; i<=12; i++) t.update(3.6+i*.05);
        close("negative bench sweep continues with bad encoders", -120, t.getCommandedAngle());
        t.aim(30, 0);
        close("tracking also works without startup calibration", 30, t.getTarget());
        int writes = h.writes;
        t.stop(); t.update(4.5);
        check("Stop blocks bench fallback output", h.writes == writes);

        h = new FakeHardware(c);
        h.badVoltage = true;
        t = new TurretController2026(Mode.TRACKING, c, h, 0);
        t.start(0, false); t.update(7);
        check("bench startup timeout permits servo-only sweep", t.getState() == State.READY
                && t.isServoOnlyFallback() && t.canShoot(7));
        t.setTarget(60); t.update(7.1);
        check("invalid analog cannot latch bench fault after fallback", t.getState() == State.READY
                && t.getCommandedAngle() > 0);
    }

    private static void benchRebuildCalibration() {
        Config physical = new Config();
        physical.absoluteOffset = -72;
        Config c = new Config();
        c.absoluteOffset = 55; // Previous assembly's calibration is deliberately wrong.
        c.servoZeroOffset = -3;
        c.benchControlsEnabled = true;
        FakeHardware h = new FakeHardware(physical);
        h.origin = 12345; // The hub counter is never reset.
        TurretController2026 t = new TurretController2026(Mode.TRACKING, c, h, 0);
        t.update(.1);
        check("bench init cannot enable trim before capture", !t.setBenchEncoderTrim(true));
        check("hand-centered zero capture works in Init", t.captureBenchZero());
        check("Init capture never writes a servo", h.writes == 0);
        check("Init capture never resets the hub counter", h.origin == 12345);
        close("hand capture learns rebuilt analog offset", -72, t.getBenchAbsoluteOffset());
        close("hand capture retains independent servo mapping", -3, t.getServoOffset());
        h.angle = 10;
        t.update(.2);
        near("hand motion after Init capture is retained", 10, t.getBenchQuadratureAngle(), .05);
        close("analog motion after Init capture", 10, t.getBenchAnalogAngle());
        t.startBench(.3);
        check("bench Play starts ready without calibration wait", t.getState() == State.READY);
        check("bench Play starts without encoder trim", !t.isBenchEncoderTrimEnabled());
        close("bench Play keeps captured encoder reference", 10, t.getBenchAnalogAngle());
        double before = h.left;
        t.setBenchTuning(6, -3);
        t.update(.4);
        close("live differential applies without restart", before - 2.0/355, h.left);
        close("applied differential is visible", 6, t.getAppliedDifferential());
        check("learn servo mapping independently from hand zero", t.learnBenchServoZero());
        close("rebuilt servo mapping uses analog measurement", 7, t.getServoOffset());
        close("learning servo mapping does not reset encoder zero", 10, t.getBenchAnalogAngle());
        h.angle = 0;
        t.update(.5);
        close("return to hand reference reads zero", 0, t.getBenchAnalogAngle());
        check("operator can enable trim after capture", t.setBenchEncoderTrim(true));
        check("zero capture rejected while trim is active", !t.captureBenchZero());
        t.update(.6);
        h.origin += 300;
        t.update(.7); t.update(1.0);
        check("bad quadrature falls back without stopping sweep", t.isServoOnlyFallback()
                && !t.isBenchEncoderTrimEnabled() && t.getState() == State.READY);
        check("count error stays visible in diagnostic angle", Math.abs(t.getBenchQuadratureAngle()) > 14);
        close("analog diagnostic remains independent of missed counts", 0, t.getBenchAnalogAngle());
        check("fallback requires recapture before trim", !t.setBenchEncoderTrim(true));
        t.aim(40, 0);
        t.update(1.1); t.update(1.2);
        close("goal tracking works with trim disabled after fallback", 40, t.getCommandedAngle());
        check("bench reference cannot become competition handoff", t.snapshot() == null);
        // Capture at a known physical zero using a nonzero held command. Neither servo should jump.
        t.setBenchTuning(6, t.getServoOffset());
        double left = h.left, right = h.right;
        check("running bench can explicitly recapture physical zero", t.captureBenchZero());
        t.update(1.3);
        close("running capture preserves left output", left, h.left);
        close("running capture preserves right output", right, h.right);
        check("recapture permits trim again", t.setBenchEncoderTrim(true));
        t.setBenchEncoderTrim(false);
        // Cross the analog wrap and sweep more than one analog period (200 turret degrees).
        h.angle = 90; t.update(1.4);
        h.angle = 180; t.update(1.5);
        h.angle = 250; t.update(1.6);
        close("analog diagnostic unwraps independently through a full encoder turn", 250, t.getBenchAnalogAngle());
        h.badVoltage = true;
        t.update(1.7);
        h.badVoltage = false;
        t.update(1.8);
        check("invalid analog sample requires fresh diagnostic reference", Double.isNaN(t.getBenchAnalogAngle()));
        check("bad analog does not stop servo-only testing", t.getState() == State.READY);
        check("bad analog reference blocks trim", !t.setBenchEncoderTrim(true));
        t.setTarget(-70);
        t.update(1.9);
        check("capture rejected during a command ramp", !t.captureBenchZero());
        t.update(2.0); t.update(2.1);
        check("recapture restores analog diagnostic after a bad sample", t.captureBenchZero());
        close("analog diagnostic reset after recapture", 0, t.getBenchAnalogAngle());
        t.setTarget(130);
        for (int i=1; i<=5; i++) t.update(2.1+i*.1);
        check("capture at clipped preload endpoint rejected without moving outputs", !t.captureBenchZero());
        int writes = h.writes;
        t.stop();
        check("Stop blocks zero capture", !t.captureBenchZero());
        t.update(3);
        check("Stop blocks all bench servo writes", h.writes == writes);

        Config normal = new Config();
        TurretController2026 production = new TurretController2026(Mode.TRACKING, normal, new FakeHardware(normal), 0);
        boolean rejected = false;
        try { production.startBench(0); } catch (IllegalStateException expected) { rejected = true; }
        check("normal opmodes cannot use bench calibration controls", rejected);
        Config wrong = new Config();
        wrong.absoluteOffset = 100;
        wrong.benchControlsEnabled = true;
        FakeHardware hw = new FakeHardware(physical);
        TurretController2026 noCapture = new TurretController2026(Mode.TRACKING, wrong, hw, 0);
        noCapture.startBench(0); noCapture.update(10);
        check("old offsets cannot prevent servo-only startup without capture", noCapture.getState() == State.READY
                && !noCapture.isCalibrated() && hw.writes > 0);
    }

    private static TurretController2026 calibrated(Config c, FakeHardware h) {
        TurretController2026 t = new TurretController2026(Mode.TRACKING, c, h, 0);
        t.start(0, true);
        for (int i=1;i<=21;i++) t.update(i*.1);
        return t;
    }

    private static void startupAnalogValidation() {
        Config c=new Config();FakeHardware h=new FakeHardware(c);
        TurretController2026 t=new TurretController2026(Mode.TRACKING,c,h,0);
        t.start(0,false);t.update(.1);t.update(.2);t.update(1.9);
        h.phaseErrorDegrees=120;t.update(2.0);
        check("finite spike at calibration decision cannot fault or calibrate",t.getState()==State.CENTERING && !t.isCalibrated());
        close("spike cannot change servo zero",c.servoZeroOffset,t.getServoOffset());
        h.phaseErrorDegrees=0;t.update(2.02);t.update(2.08);
        check("good readings rebuild the full stability window",!t.isCalibrated());
        t.update(2.20);
        check("calibration recovers after isolated phase spike",t.isCalibrated());
        close("accepted zero excludes phase spike",0,t.getMeasuredAngle());

        h=new FakeHardware(c);t=new TurretController2026(Mode.TRACKING,c,h,0);
        t.start(0,false);t.update(.1);t.update(.2);h.badVoltage=true;t.update(2.0);
        check("invalid analog sample resets calibration window",t.getState()==State.CENTERING && t.getStartupAnalogStableSeconds()==0);
        h.badVoltage=false;t.update(2.03);t.update(2.10);t.update(2.21);
        check("calibration recovers after invalid analog sample",t.isCalibrated());

        h=new FakeHardware(c);t=new TurretController2026(Mode.TRACKING,c,h,0);t.start(0,false);
        for(int i=1;i<=125;i++) {h.phaseErrorDegrees=i%2==0?40:-40;t.update(i*.05);}
        check("persistently unstable finite analog times out",t.getState()==State.FAULT && t.getStatus().contains("timed out"));

        Config wrap=new Config();wrap.absoluteOffset=-199.9;
        h=new FakeHardware(wrap);t=new TurretController2026(Mode.TRACKING,wrap,h,0);t.start(0,false);
        for(int i=1;i<=21 && !t.isCalibrated();i++) {h.phaseErrorDegrees=i%2==0?-.2:.2;t.update(i*.1);}
        check("startup window tolerates valid phase wrap",t.isCalibrated());
        near("phase wrap does not average toward 180 degrees",0,t.getMeasuredAngle(),.2);

        h=new FakeHardware(c);t=new TurretController2026(Mode.TRACKING,c,h,0);t.start(0,false);
        t.update(2.1);t.update(2.1);t.update(2.1);
        check("duplicate timestamps do not count as fresh stable samples",!t.isCalibrated());
        t.update(2.3);check("window still needs three fresh readings",!t.isCalibrated());
        t.update(2.4);check("three fresh readings can complete stable window",t.isCalibrated());
        Config invalid=new Config();invalid.startupAnalogTolerance=Double.NaN;
        t=new TurretController2026(Mode.TRACKING,invalid,new FakeHardware(invalid),0);
        check("invalid validation setting faults before outputs",t.getState()==State.FAULT);
    }

    private static void handoffTransientReadings() {
        Config c=new Config();FakeHardware h=new FakeHardware(c);h.angle=6;
        TurretController2026 auto=calibrated(c,h);h.angle=40;
        TurretController2026.Snapshot reference=auto.snapshot();int writes=h.writes;
        h.phaseErrorDegrees=100;
        TurretController2026 tele=new TurretController2026(Mode.TRACKING,c,h,3);
        check("first bad phase queues rather than rejects valid reference",tele.restore(reference));
        h.phaseErrorDegrees=0;tele.update(3.04);h.angle=45;tele.update(3.10);h.angle=50;tele.update(3.21);
        check("reference survives first-sample spike while coasting",tele.isCalibrated() && tele.isRestoredFromAutonomous());
        near("handoff still accounts for quadrature motion",50,tele.getMeasuredAngle(),.05);
        close("handoff spike cannot relearn servo zero",6,tele.getServoOffset());
        check("reference checks never move turret during Init",h.writes==writes);

        h.phaseErrorDegrees=100;tele.start(3.25,false);
        check("bad phase exactly at Play holds outputs without recentering",tele.isHandoffPending()
                && tele.getState()==State.WAITING_FOR_PLAY && !tele.canShoot(3.25) && h.writes==writes);
        h.phaseErrorDegrees=0;tele.update(3.29);tele.update(3.37);tele.update(3.46);
        check("Play resumes valid reference after transient",tele.getState()==State.READY && tele.canShoot(3.46)
                && tele.isRestoredFromAutonomous());
        near("transient at Play does not command center",50,tele.getTarget(),.05);
        check("handoff has no servo jump at deferred start",h.writes==writes);

        h.phaseErrorDegrees=100;
        TurretController2026 stopped=new TurretController2026(Mode.TRACKING,c,h,4);
        stopped.restore(reference);stopped.start(4.02,false);stopped.stop();
        h.phaseErrorDegrees=0;stopped.update(4.04);stopped.update(4.12);stopped.update(4.21);
        check("Stop prevents deferred Play from later enabling outputs",!stopped.canShoot(4.21) && h.writes==writes);

        TurretController2026 noisy=new TurretController2026(Mode.TRACKING,c,h,5);
        noisy.restore(reference);
        for(int i=1;i<=122;i++) {h.phaseErrorDegrees=i%2==0?0:100;noisy.update(5+i*.05);}
        check("indefinitely inconclusive handoff has bounded validation time",!noisy.isHandoffPending()
                && !noisy.isCalibrated() && h.writes==writes);

        Config wrap=new Config();wrap.absoluteOffset=-199.9;
        FakeHardware hw=new FakeHardware(wrap);TurretController2026 aw=calibrated(wrap,hw);
        TurretController2026.Snapshot sw=aw.snapshot();hw.angle=.3;
        TurretController2026 tw=new TurretController2026(Mode.TRACKING,wrap,hw,3);tw.restore(sw);
        hw.angle=.6;tw.update(3.08);hw.angle=.9;tw.update(3.18);
        check("moving handoff accepts real 360-to-zero phase crossing",tw.isCalibrated() && !tw.isHandoffPending());
    }

    private static void settledErrorAssist() {
        Config c=new Config();c.outerKp=.32;c.outerKi=.15;c.settledAssistEnabled=true;
        FakeHardware h=new FakeHardware(c);TurretController2026 t=calibrated(c,h);
        t.setIntegralMotionAllowed(true);t.setTarget(-77);h.angle=-72.5;h.phaseErrorDegrees=2.1*c.encoderRatio;
        for(int i=1;i<=30;i++)t.update(2.1+i*.05);
        close("default/autonomous caller does not opt in",0,t.getSettledAssistDegrees());
        t.setAngleAssistAllowed(true);t.update(3.65);
        check("settled assist waits for dwell",t.getSettledAssistState().equals("SETTLING"));
        close("dwell does not add new feed delay or output",0,t.getSettledAssistDegrees());
        for(int i=1;i<=30;i++)t.update(3.65+i*.05);
        close("both encoders support capped negative correction",-1,t.getSettledAssistDegrees());
        check("original2degree integral guard remains",t.getIntegralState().equals("RESET_ENCODER_DISAGREEMENT"));
        check("assist does not accumulate integral outside trust",t.getIntegralTrimDegrees()==0);
        c.negativeAngleAssistEnabled=true;t.update(5.2);
        close("old angle assist does not stack",0,t.getAngleAssistDegrees());
        h.phaseErrorDegrees=.5*c.encoderRatio;t.setTarget(30);h.angle=26;
        for(int i=1;i<=30;i++)t.update(5.2+i*.05);
        check("positive error receives positive bounded help",t.getSettledAssistDegrees()>.8 && t.getSettledAssistDegrees()<=1);
        near("both sensor errors determine common correction",3.5,t.getSettledCommonErrorDegrees(),.03);
        c.maxTrim=.25;t.update(6.75);
        check("existing totaltrim clamp still holds",Math.abs(t.getAppliedFeedbackTrimDegrees())<=.250001);
        c.maxTrim=8;h.angle=29;h.phaseErrorDegrees=2*c.encoderRatio;t.update(6.8);t.update(6.85);
        close("conflicting sensor directions clear help",0,t.getSettledAssistDegrees());
        check("conflict reason logged",t.getSettledAssistState().equals("ENCODER_DIRECTION_CONFLICT"));
        h.angle=26;h.phaseErrorDegrees=3.2*c.encoderRatio;t.update(6.9);t.update(6.95);
        close("larger disagreement blocks nonintegrating help",0,t.getSettledAssistDegrees());
        check("disagreement reason logged",t.getSettledAssistState().equals("ENCODER_DISAGREEMENT"));
        h.phaseErrorDegrees=0;
        for(int i=1;i<=25;i++)t.update(6.95+i*.05);
        t.setIntegralMotionAllowed(false);t.update(8.25);
        close("motion clears helper without changing shooting permission",0,t.getSettledAssistDegrees());
        check("motion reason",t.getSettledAssistState().equals("CHASSIS_MOTION"));
        t.setIntegralMotionAllowed(true);c.settledAssistEnabled=false;t.update(8.3);
        close("live disable clears helper",0,t.getSettledAssistDegrees());
        c.settledAssistEnabled=true;
        for(int i=1;i<=25;i++)t.update(8.3+i*.05);
        t.update(9.8);check("stale loop blocks helper",t.getSettledAssistState().equals("CONTROL_SAMPLE_GAP"));
        t.stop();close("Stop clears helper",0,t.getSettledAssistDegrees());
        check("Stop reason",t.getSettledAssistState().equals("STOP"));
        double baseline=stationaryPlant(false),assisted=stationaryPlant(true);
        check("closed-loop bounded helper reduces simulated servo bias",assisted<baseline-.25);
    }

    private static double stationaryPlant(boolean enabled) {
        Config c=new Config();c.outerKp=.32;c.settledAssistEnabled=enabled;
        FakeHardware h=new FakeHardware(c);TurretController2026 t=calibrated(c,h);
        t.setIntegralMotionAllowed(true);t.setAngleAssistAllowed(true);t.setTarget(-60);
        h.angle=-56;h.phaseErrorDegrees=2.1*c.encoderRatio;
        for(int i=1;i<=200;i++) {
            t.update(2.1+i*.05);
            double requested=t.getCommandedAngle()+t.getAppliedFeedbackTrimDegrees();
            h.angle+=.2*(requested+4-h.angle);
        }
        return Math.abs(t.getTarget()-t.getMeasuredAngle());
    }

    private static void negativeAngleAssist() {
        Config c = new Config(); c.negativeAngleAssistEnabled = true; c.outerKp = .32;
        FakeHardware h = new FakeHardware(c); TurretController2026 t = calibrated(c,h);
        t.setIntegralMotionAllowed(true); t.setTarget(-80); h.angle = -76;
        for(int i=1;i<=30;i++) t.update(2.1+i*.05);
        close("autonomous/default caller does not opt in",0,t.getAngleAssistDegrees());
        t.setAngleAssistAllowed(true);
        for(int i=1;i<=20;i++) t.update(3.6+i*.05);
        near("negative residual gets modest corrective trim",-.75,t.getAngleAssistDegrees(),.02);
        check("assist moves output toward target without changing target",t.getAppliedFeedbackTrimDegrees() < -1.9 && t.getTarget()==-80);
        h.angle=-60; for(int i=1;i<=20;i++)t.update(4.6+i*.05);
        close("assist respects one-degree cap",-1,t.getAngleAssistDegrees());
        c.maxTrim=.5; t.update(5.65);
        check("existing total trim limit still holds",Math.abs(t.getAppliedFeedbackTrimDegrees())<=.500001);
        c.maxTrim=8; h.angle=-84;
        for(int i=1;i<=20;i++) t.update(5.65+i*.05);
        close("opposite calibration error does not receive fixed offset",0,t.getAngleAssistDegrees());
        h.angle=-76; t.update(6.7);t.update(6.75);
        check("assist gradually ramps",t.getAngleAssistDegrees()<0 && t.getAngleAssistDegrees()>=-.100001);
        c.negativeAngleAssistEnabled=false;t.update(6.8);
        close("Panels disable removes trial immediately",0,t.getAngleAssistDegrees());
        c.negativeAngleAssistEnabled=true;t.setTarget(-60);h.angle=-56;
        for(int i=1;i<=20;i++)t.update(6.8+i*.05);
        near("angle fade is half strength at minus60",-.375,t.getAngleAssistDegrees(),.02);
        t.setIntegralMotionAllowed(false);t.update(7.85);
        close("moving chassis removes trial without blocking volley",0,t.getAngleAssistDegrees());
        t.setIntegralMotionAllowed(true);t.setTarget(0);h.angle=4;
        for(int i=1;i<=20;i++)t.update(7.85+i*.05);
        close("center unchanged",0,t.getAngleAssistDegrees());
        t.setTarget(-80);h.angle=-76;
        for(int i=1;i<=20;i++)t.update(8.85+i*.05);
        h.phaseErrorDegrees=5*c.encoderRatio;t.update(9.9);
        close("encoder disagreement disables assist",0,t.getAngleAssistDegrees());
        t.stop();close("Stop clears trial",0,t.getAngleAssistDegrees());
    }

    private static void integralCorrection() {
        Config c = new Config();c.outerKp=.33;c.outerKi=.15;c.maxIntegralTrim=4;
        FakeHardware h = new FakeHardware(c);TurretController2026 t=calibrated(c,h);
        t.setIntegralMotionAllowed(true);t.setTarget(4);
        for(int i=1;i<=30;i++)t.update(2.1+i*.05);
        check("steady bias builds bounded integral",t.getIntegralTrimDegrees()>.5 && t.getIntegralTrimDegrees()<=4);
        double learned=t.getIntegralTrimDegrees();
        t.setIntegralMotionAllowed(false);t.update(3.65);
        close("brief chassis motion retains integral",learned,t.getIntegralTrimDegrees());
        check("brief motion reason recorded",t.getIntegralState().equals("PAUSED_CHASSIS_MOTION"));
        t.setIntegralMotionAllowed(true);t.update(3.7);
        check("accumulation resumes after brief motion",t.getIntegralTrimDegrees()>learned);
        t.setIntegralMotionAllowed(false);t.update(3.75);t.update(3.85);t.update(3.95);t.update(4.06);
        close("sustained chassis motion clears integral",0,t.getIntegralTrimDegrees());
        check("reset reason retained",t.getIntegralResetReason().equals("SUSTAINED_CHASSIS_MOTION"));
        t.setIntegralMotionAllowed(true);
        for(int i=1;i<=300;i++)t.update(4.06+i*.05);
        close("persistent bias reaches integral cap",4,t.getIntegralTrimDegrees());
        t.setTarget(40);t.update(19.11);
        close("large target change resets integral",0,t.getIntegralTrimDegrees());
        check("target jump has explicit reset reason",t.getIntegralResetReason().equals("TARGET_JUMP"));
        for(int i=1;i<=30;i++)t.update(19.11+i*.05);
        close("saturated trim does not wind up integral",0,t.getIntegralTrimDegrees());
        t.setTarget(4);for(int i=1;i<=30;i++)t.update(20.61+i*.05);
        check("integral can restart at new stable target",t.getIntegralTrimDegrees()>0);
        c.outerKi=0;t.update(22.16);close("live disable removes integral",0,t.getIntegralTrimDegrees());
        check("test exercised actual correction",learned>0);
    }

    private static void cachedDiagnostics() {
        Config c = new Config();
        c.outerKp = .33; c.maxTrim = 8;
        FakeHardware h = new FakeHardware(c);
        TurretController2026 t = calibrated(c, h);
        check("startup summary contains analog/reference/mapping",t.getCalibrationSummary().contains("settled_analog_phase_deg=")
                && t.getCalibrationSummary().contains("quad_reference_deg=")
                && t.getCalibrationSummary().contains("resolved_center_deg=")
                && t.getCalibrationSummary().contains("learned_servo_zero_deg="));
        t.setTarget(10); t.update(5);
        close("cached feedback trim", 3.3, t.getAppliedFeedbackTrimDegrees());
        close("cached controller error", 10, t.getFeedbackErrorDegrees());
        t.setTarget(20);
        close("later request does not rewrite sampled error", 10, t.getFeedbackErrorDegrees());
        check("small trim not limited", !t.isFeedbackTrimLimited());
        t.setTarget(80); t.update(5.1);
        close("feedback cap is cached", 8, t.getAppliedFeedbackTrimDegrees());
        check("trim cap visible", t.isFeedbackTrimLimited());
        h.phaseErrorDegrees = 3.6;
        t.update(5.2);
        close("modulo encoder disagreement in turret degrees", 2, t.getEncoderDisagreementDegrees());
        close("signed analog-minus-quad error retained",2,t.getSignedEncoderDisagreementDegrees());
        double voltage = h.absoluteVoltage();
        h.encodersForbidden = true;
        close("raw voltage getter uses cached sample", voltage, t.getRawVoltage());
        close("disagreement getter does not read hardware", 2, t.getEncoderDisagreementDegrees());
        t.getRawDegrees(); t.getCachedEncoderTicks(); t.getLeftPosition(); t.getRightPosition();
        t.getAppliedFeedbackTrimDegrees(); t.isFeedbackTrimLimited();
        check("diagnostic getters remain read only", true);
    }

    private static final class FakeHardware implements TurretController2026.Hardware {
        final Config config;
        double angle, left, right, phaseErrorDegrees;
        int origin, writes;
        boolean encodersForbidden, badVoltage;
        FakeHardware(Config config) { this.config = config; }
        int ticks() { return origin + (int) Math.round(angle * config.countsPerDegree() / config.quadSign); }
        public int encoderTicks() {
            if (encodersForbidden) throw new AssertionError("FIXED mode read quadrature encoder");
            return ticks();
        }
        public double absoluteVoltage() {
            if (encodersForbidden) throw new AssertionError("FIXED mode read analog encoder");
            if (badVoltage) return Double.NaN;
            double raw = (angle - config.absoluteOffset) * config.encoderRatio / config.absoluteSign + phaseErrorDegrees;
            raw = (raw % 360 + 360) % 360;
            return raw / 360 * config.absoluteMaxVoltage;
        }
        public void writeServos(double l, double r) { left = l; right = r; writes++; }
    }

    private static void close(String label, double expected, double actual) { near(label, expected, actual, 1e-8); }
    private static void near(String label, double expected, double actual, double tolerance) {
        check(label + " (expected " + expected + ", got " + actual + ")",
                Double.isFinite(actual) && Math.abs(expected - actual) <= tolerance);
    }
    private static void check(String label, boolean passed) {
        checks++;
        if (!passed) throw new AssertionError(label);
    }
}

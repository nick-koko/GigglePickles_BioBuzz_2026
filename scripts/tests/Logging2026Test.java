import java.io.File;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.nio.file.Files;
import java.util.*;
import org.firstinspires.ftc.teamcode.logging.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.pedroPathing.Pickles2026Teleop;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotCalibrationTable2026;
import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/** Desktop checks against production logging code; no Android Init or robot hardware. */
public final class Logging2026Test {
    private static int checks;
    public static void main(String[] args) throws Exception {
        // This fixture supplies the new required stage; no robot hardware is optional in production.
        Field requiredFeeder=IntakeWithSensorsSubsystem2026.class.getDeclaredField("feederMotor");
        requiredFeeder.setAccessible(true);
        requiredFeeder.set(IntakeWithSensorsSubsystem2026.INSTANCE,Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class},(p,m,a)->{
                    if(m.getName().equals("getVelocity")||m.getName().equals("getPower"))return 0.0;
                    if(m.getName().equals("setPower")||m.getName().equals("setVelocity"))return null;
                    throw new AssertionError("Unexpected feeder access "+m.getName());
                }));
        schemaAndDetail();
        cachedTurretDiagnostics();
        diagnosticReasonEvents();
        sequenceStartOccupancy();
        gateAndCompensationLogging();
        predictiveAimLogging();
        eventsAndPause();
        shooterProfileEvents();
        intakeRecoveryAndOverrideEvents();
        experimentContextAndEvents();
        detailSwitchAvoidsMotorReads();
        configurationIncludesCalibration();
        deferredWrites();
        checkpointPolicy();
        writerAndErrors();
        System.out.println("Passed " + checks + " logging checks.");
    }

    private static void cachedTurretDiagnostics() throws Exception {
        org.firstinspires.ftc.teamcode.util.TurretController2026.Config config =
                new org.firstinspires.ftc.teamcode.util.TurretController2026.Config();
        org.firstinspires.ftc.teamcode.util.TurretController2026 controller =
                new org.firstinspires.ftc.teamcode.util.TurretController2026(
                    org.firstinspires.ftc.teamcode.util.TurretController2026.Mode.TRACKING, config,
                    new org.firstinspires.ftc.teamcode.util.TurretController2026.Hardware() {
                        public int encoderTicks() { return 123; }
                        public double absoluteVoltage() { return 1.2; }
                        public void writeServos(double l, double r) { throw new AssertionError("logging wrote servo"); }
                    }, 0);
        Method copy = RobotLogging2026.class.getDeclaredMethod("copyTurretDiagnostics", RobotLogFrame2026.class,
                org.firstinspires.ftc.teamcode.util.TurretController2026.class);
        copy.setAccessible(true);
        RobotLogFrame2026 frame = new RobotLogFrame2026();
        copy.invoke(null, frame, controller);
        Object[] values = frame.values("SAMPLE", "");
        Map<String,Object> row = new HashMap<>();
        for (int i=0;i<values.length;i++) row.put(RobotLogFrame2026.HEADER[i],values[i]);
        check("basic CSV records cached raw quadrature", row.get("turret_raw_quad_ticks").equals(123.0));
        check("basic CSV records raw analog voltage", row.get("turret_raw_analog_voltage").equals(1.2));
        check("uncalibrated disagreement remains unknown", Double.isNaN((Double)row.get("turret_encoder_disagreement_deg")));
        check("passive Init has no invented servo command", Double.isNaN((Double)row.get("turret_left_command")));
        check("basic CSV contains trim-limit state", row.get("turret_trim_limited").equals(false));
        check("unapplied feedback error remains unknown", Double.isNaN((Double)row.get("turret_feedback_error_deg")));
        check("learned servo zero is present in basic CSV", row.get("turret_learned_servo_zero_deg").equals(config.servoZeroOffset));
        check("settled correction logged",row.get("turret_settled_assist_deg").equals(0.0));
        check("settled state logged",row.get("turret_settled_assist_state").equals("DISABLED"));
        check("unavailable common error stays unknown",Double.isNaN((Double)row.get("turret_common_error_deg")));
        check("basic CSV includes separate angle-assist contribution", row.get("turret_angle_assist_deg").equals(0.0));
        check("basic CSV includes sampled integral contribution", row.get("turret_integral_trim_deg").equals(0.0));
        check("absent turret retains unknown encoder", Double.isNaN(new RobotLogFrame2026().turretRawQuadTicks));
        check("absent turret retains unknown trim limit", new RobotLogFrame2026().turretTrimLimited == null);
        // Match the active Pickles2026Teleop caller: robotAvailable=true enables turret capture.
        Field currentController = TurretSubsystem2026.class.getDeclaredField("controller");
        currentController.setAccessible(true);
        Object original = currentController.get(TurretSubsystem2026.INSTANCE);
        RobotLogging2026 teleopLog = new RobotLogging2026();
        teleopLog.start("Pickles2026Teleop", "TELEOP", new ShotSequenceController2026(), true);
        teleopLog.setShotRpmReady(true);
        teleopLog.setShotGateDiagnostics("PREPARATION_RETAINED","READY");
        teleopLog.setHeldShotRpm(3150);
        teleopLog.setShotTuningContext(2999, 53.5, true,
                new IntakeWithSensorsSubsystem2026.ShotFeedPowers(.4,.4,.28));
        Method capture = RobotLogging2026.class.getDeclaredMethod("capture",
                com.pedropathing.geometry.Pose.class, com.pedropathing.follower.Follower.class,
                String.class, String.class, String.class, long.class);
        capture.setAccessible(true);
        try {
            currentController.set(TurretSubsystem2026.INSTANCE, controller);
            RobotLogFrame2026 actual = (RobotLogFrame2026) capture.invoke(teleopLog,
                    null, null, "TELEOP", "TURRET TARGET", "SHOT MAP", System.nanoTime());
            check("Pickles2026Teleop capture includes raw turret ticks", actual.turretRawQuadTicks == 123);
            check("Pickles2026Teleop capture includes analog sample", actual.turretAnalogVoltage == 1.2);
            check("Pickles2026Teleop capture includes trim state", actual.turretTrimLimited != null);
            check("Pickles2026Teleop capture includes RPM-ready status", actual.shotRpmReady.equals(true));
            check("Pickles2026Teleop capture includes gate diagnostics",actual.shotRpmGateReason.equals("PREPARATION_RETAINED")
                    && actual.shotPermissionReason.equals("READY"));
            check("basic capture includes true requested power",actual.shooterPowerRequest == ShooterSubsystem2026.INSTANCE.getOutputBeforeSlew());
            check("basic capture includes slew-limit flag",actual.shooterSlewLimited == ShooterSubsystem2026.INSTANCE.wasSlewLimited());
            check("basic capture includes active upward rate",actual.shooterActiveSlewUp == ShooterSubsystem2026.INSTANCE.getActiveSlewUpPerSecond());
            check("manual tuning logs independent automatic reference", actual.automaticMapRpm==2999 && actual.automaticMapAimX==53.5 && actual.shotTuningMode);
            check("normal CSV logs selected feed profile", actual.selectedIntakePower==.4 && actual.selectedTransferPower==.4 && actual.selectedFeederPower==.28);
            check("normal CSV copies cached applied feed output", actual.appliedFeederPower==IntakeWithSensorsSubsystem2026.INSTANCE.getAppliedFeederPower()
                    && actual.intakeControlMode.equals(IntakeWithSensorsSubsystem2026.INSTANCE.getAppliedControlMode()));
            check("normal TeleOp CSV includes actual held RPM",actual.shotRpmHeld && actual.heldShotRpm==3150);
            check("normal TeleOp CSV includes load support",actual.shooterFeedingLoadSupportPower == ShooterSubsystem2026.INSTANCE.getFeedingLoadSupportPower());
            check("Pickles2026Teleop capture includes recovery power", actual.shooterRecoveryAssistPower ==
                    ShooterSubsystem2026.INSTANCE.getRecoveryAssistPower());
        } finally {
            currentController.set(TurretSubsystem2026.INSTANCE, original);
            teleopLog.stop();
        }
    }

    private static void diagnosticReasonEvents() {
        List<Object[]> rows = new ArrayList<>();
        MatchLogRecorder2026 recorder = new MatchLogRecorder2026((d,v)->{ rows.add(v); return true; });
        RobotLogFrame2026 first = new RobotLogFrame2026();
        first.turretCalibrationSummary = "source=STARTUP_CENTER settled_analog_phase_deg=200 resolved_center_deg=2 quad_reference_deg=20 learned_servo_zero_deg=-1";
        recorder.update(first,true,50);
        RobotLogFrame2026 next = new RobotLogFrame2026();next.timeMs=20;
        next.turretCalibrationSummary=first.turretCalibrationSummary;
        next.turretIntegralResetCount=1;next.turretIntegralResetReason="TARGET_JUMP";
        next.fireRequested=true;next.shotRpmGateReason="PREPARATION_OUTSIDE_RPM_BAND";
        next.shotPermissionReason=next.shotRpmGateReason;
        recorder.update(next,true,50);
        check("cached calibration emits once",count(rows,"TURRET_CALIBRATION")==1);
        check("integral reset emits explicit reason",count(rows,"TURRET_INTEGRAL_RESET")==1);
        check("held trigger gate reason emits event",count(rows,"SHOT_GATE_REASON")==1);
        recorder.update(next,true,50);
        check("unchanged diagnostic state does not spam events",count(rows,"TURRET_CALIBRATION")==1
                &&count(rows,"TURRET_INTEGRAL_RESET")==1 &&count(rows,"SHOT_GATE_REASON")==1);
    }

    private static void schemaAndDetail() throws Exception {
        check("match schema width", new RobotLogFrame2026().values("SAMPLE", "").length == RobotLogFrame2026.HEADER.length);
        check("unique match columns", new HashSet<>(Arrays.asList(RobotLogFrame2026.HEADER)).size() == RobotLogFrame2026.HEADER.length);
        check("unique detail columns", new HashSet<>(Arrays.asList(RobotLogging2026.DETAIL_HEADER)).size() == RobotLogging2026.DETAIL_HEADER.length);
        check("memory storage is default", RobotLogging2026.STORAGE_MODE == RobotLogging2026.StorageMode.MEMORY_UNTIL_STOP);
        check("practice-only flags default off", !RobotLogging2026.PRACTICE_MODE && !RobotLogging2026.ENABLE_POST_SHOT_PRACTICE_WRITES);
        ShotSequenceController2026 shots = new ShotSequenceController2026();
        RobotLogging2026 logging = new RobotLogging2026();
        logging.start("Test", "TUNING", shots, false);
        Method details = RobotLogging2026.class.getDeclaredMethod("detailValues", long.class);
        details.setAccessible(true);
        Object[] values = (Object[])details.invoke(logging, System.nanoTime());
        check("detail schema matches actual capture", values.length == RobotLogging2026.DETAIL_EXTRA_HEADER.length);
        Map<String,Object> row = new HashMap<>();
        for (int i=0;i<values.length;i++) row.put(RobotLogging2026.DETAIL_EXTRA_HEADER[i],values[i]);
        check("pre-shot rundown diagnostic aligned", row.get("shooter_pre_shot_rundown_power")
                .equals(ShooterSubsystem2026.INSTANCE.getPreShotRundownPower()));
        check("turret damping column present without hardware",row.get("turret_feedback_damping_deg").equals(Double.NaN));
        check("PID field aligned", row.get("kP").equals(ShooterSubsystem2026.kP));
        check("voltage field aligned", row.get("voltage_comp_max_gain").equals(ShooterSubsystem2026.VOLTAGE_COMP_MAX_GAIN));
        check("boost config aligned", row.get("boost_enabled_for_sequence").equals(false));
        check("cached controller target aligned", row.get("controller_target_rpm")
                .equals(ShooterSubsystem2026.INSTANCE.getControllerTargetFlywheelRpm()));
        check("startup flag aligned", row.get("startup_profile_enabled").equals(ShooterSubsystem2026.ENABLE_STARTUP_PROFILE));
        check("asymmetric flag aligned", row.get("asymmetric_slew_enabled").equals(ShooterSubsystem2026.ENABLE_ASYMMETRIC_SLEW));
        check("active up limit aligned", row.get("active_slew_up_per_s").equals(ShooterSubsystem2026.INSTANCE.getActiveSlewUpPerSecond()));
        check("active down limit aligned", row.get("active_slew_down_per_s").equals(ShooterSubsystem2026.INSTANCE.getActiveSlewDownPerSecond()));
        check("controller-sample override aligned", row.get("controller_sample_override_floor").equals(ShooterSubsystem2026.INSTANCE.getSampleOverrideFloor()));
        check("boost voltage gain aligned", row.get("boost_voltage_gain").equals(1.0));
        check("boost taper multiplier aligned", row.get("boost_overspeed_multiplier").equals(1.0));
        check("boost effective floor aligned", row.get("boost_floor_effective").equals(0.0));
        check("ongoing beam recovery default enabled",row.get("sustained_beam_recovery_enabled").equals(true));
        check("beam confirmation setting aligned",row.get("sustained_beam_confirm_s").equals(.1));
        check("intake override request aligned",row.get("intake_override_held").equals(false));
        check("cached beam confirmation timer aligned",row.get("beam_shooter_confirm_s").equals(0.0));
        check("feeder RPM setting aligned",row.get("feeder_forward_setting_rpm").equals(IntakeWithSensorsSubsystem2026.FEEDER_FORWARD_RPM));
        check("feeder shooting setting aligned",row.get("shoot_feeder_setting_power").equals(IntakeWithSensorsSubsystem2026.SHOOT_FEEDER_POWER));
        check("feeder stop delay aligned",row.get("feeder_stop_delay_setting_ms").equals(0.0));
        check("feeder measured speed aligned",row.get("feeder_motor_rpm").equals(0.0));
        check("feeder stop state aligned",row.get("feeder_stopped_for_beam").equals(false));
        check("upper-stack recovery threshold aligned",row.get("upper_stack_confirm_setting_s").equals(IntakeWithSensorsSubsystem2026.UPPER_STACK_CONFIRM_SECONDS));
        check("moving RPM limit aligned",row.get("moving_rpm_limit_setting").equals(Pickles2026Teleop.MAX_MOVING_RPM_COMPENSATION));
        check("no uninitialized turret angle invented", Double.isNaN((Double)row.get("turret_commanded_deg")));
        check("no nonexistent hood columns", Arrays.stream(RobotLogging2026.DETAIL_HEADER).noneMatch(s -> s.contains("hood")));
        logging.stop();
    }

    private static void sequenceStartOccupancy() throws Exception {
        IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
        intake.setBallCount(4);
        Field beams = intake.getClass().getDeclaredField("cachedBeamMask");
        beams.setAccessible(true); beams.setInt(intake, 15);
        ShotSequenceController2026 shots = new ShotSequenceController2026();
        shots.reset(); shots.start();
        check("start ball count preserved", shots.getStartBallCount()==4);
        check("start raw beams preserved", shots.getStartBeamMask()==15);
        check("gate preparation retains loaded occupancy",shots.isWaitingForGate() && intake.getBallCount()==4);
        Field gate=intake.getClass().getDeclaredField("shotGateCommandNanos");gate.setAccessible(true);
        gate.setLong(intake,System.nanoTime()-200_000_000L);
        shots.update();
        check("normal feed still clears tracked count", intake.getBallCount()==0);
        check("start count survives feed clear", shots.getStartBallCount()==4);
        Field start = shots.getClass().getDeclaredField("feedStartNanos");
        start.setAccessible(true); start.setLong(shots, System.nanoTime()-2_000_000_000L);
        shots.update();
        check("normal timer completion observed", !shots.isActive() && shots.getEndReason().equals("FEED_TIMER_COMPLETE"));
        shots.cancel();
        check("idle cancellation does not overwrite completion", shots.getEndReason().equals("FEED_TIMER_COMPLETE"));
        shots.start(); shots.cancel();
        check("active cancellation observed", shots.getEndReason().equals("CANCELLED"));
    }

    private static void gateAndCompensationLogging() throws Exception {
        ShotSequenceController2026 shots=new ShotSequenceController2026();shots.reset();shots.start();
        RobotLogging2026 logging=new RobotLogging2026();logging.start("Test","TUNING",shots,false);
        logging.setMovingRpmContext(3000,80,3080);
        Method capture=RobotLogging2026.class.getDeclaredMethod("capture",com.pedropathing.geometry.Pose.class,
                com.pedropathing.follower.Follower.class,String.class,String.class,String.class,long.class);
        capture.setAccessible(true);
        RobotLogFrame2026 preparing=(RobotLogFrame2026)capture.invoke(logging,null,null,"TEST","","REGRESSION",System.nanoTime());
        check("basic rows expose gate preparation",preparing.sequencePhase.equals("GATE_PREPARATION")
                && Double.isNaN(preparing.feedStartMs));
        check("actual RPM compensation retained",preparing.rpmBeforeMovingCompensation==3000
                && preparing.movingRpmCompensation==80 && preparing.rpmAfterMovingCompensation==3080);
        check("automatic build ID retained",preparing.buildId.equals(RobotLogging2026.BUILD_ID)
                && !preparing.buildId.isEmpty() && RobotLogging2026.SOURCE_SHA256.matches("[0-9a-f]{64}"));
        Field gate=IntakeWithSensorsSubsystem2026.class.getDeclaredField("shotGateCommandNanos");gate.setAccessible(true);
        gate.setLong(IntakeWithSensorsSubsystem2026.INSTANCE,System.nanoTime()-200_000_000L);shots.update();
        RobotLogFrame2026 feeding=(RobotLogFrame2026)capture.invoke(logging,null,null,"TEST","","REGRESSION",System.nanoTime());
        check("request gate and feed timestamps are distinct",feeding.sequencePhase.equals("FEEDING")
                && Double.isFinite(feeding.feedStartMs) && feeding.feedStartMs>feeding.sequenceStartMs
                && feeding.feedStartMs>feeding.gateOpenCommandMs);
        List<Object[]> rows=new ArrayList<>();MatchLogRecorder2026 recorder=new MatchLogRecorder2026((d,v)->{rows.add(v);return true;});
        recorder.update(preparing,true,1000);recorder.update(feeding,true,1000);
        check("gate and feed events survive slow basic sampling",count(rows,"SHOT_GATE_PREPARATION")==1
                && count(rows,"SHOT_FEED_START")==1);
        logging.stop();shots.cancel();
    }

    private static void predictiveAimLogging() throws Exception {
        TurretSubsystem2026 turret=TurretSubsystem2026.INSTANCE;
        org.firstinspires.ftc.teamcode.util.TurretController2026.Config c=
                new org.firstinspires.ftc.teamcode.util.TurretController2026.Config();
        c.frontOffset=180;c.minAngle=-90;c.maxAngle=90;c.benchControlsEnabled=true;
        int[] reads={0};
        org.firstinspires.ftc.teamcode.util.TurretController2026 controller=
                new org.firstinspires.ftc.teamcode.util.TurretController2026(
                org.firstinspires.ftc.teamcode.util.TurretController2026.Mode.TRACKING,c,
                new org.firstinspires.ftc.teamcode.util.TurretController2026.Hardware() {
                    public int encoderTicks() { reads[0]++;return 0; }
                    public double absoluteVoltage() { reads[0]++;return 0; }
                    public void writeServos(double l,double r) { }
                },System.nanoTime()/1e9);
        controller.startBench(System.nanoTime()/1e9);
        Field configField=turret.getClass().getDeclaredField("config"),controllerField=turret.getClass().getDeclaredField("controller");
        configField.setAccessible(true);controllerField.setAccessible(true);
        Object originalConfig=configField.get(turret),originalController=controllerField.get(turret);
        boolean enabled=TurretSubsystem2026.ENABLE_PREDICTIVE_AIM;
        double va=TurretSubsystem2026.PREDICTIVE_VELOCITY_TAU_SECONDS,ra=TurretSubsystem2026.PREDICTIVE_ROTATION_TAU_SECONDS;
        double ca=TurretSubsystem2026.PREDICTIVE_CORRECTION_TAU_SECONDS;
        double tl=TurretSubsystem2026.TRANSLATION_LOOKAHEAD_SECONDS,rl=TurretSubsystem2026.ROTATION_LOOKAHEAD_SECONDS;
        try {
            configField.set(turret,c);controllerField.set(turret,controller);
            // Place the target directly above the measured pivot to keep this travel-boundary fixture exact.
            int before=reads[0];TurretSubsystem2026.ENABLE_PREDICTIVE_AIM=false;
            turret.aimAtPredictive(1.5,100,0,0,0,10,0,.1);
            check("disabled prediction logs instantaneous aim",turret.getInstantAimDegrees()==-90
                    && turret.getPredictedAimDegrees()==-90 && !turret.wasPredictiveAimApplied());
            TurretSubsystem2026.ENABLE_PREDICTIVE_AIM=true;
            TurretSubsystem2026.PREDICTIVE_VELOCITY_TAU_SECONDS=TurretSubsystem2026.PREDICTIVE_ROTATION_TAU_SECONDS=0;
            TurretSubsystem2026.PREDICTIVE_CORRECTION_TAU_SECONDS=0;
            TurretSubsystem2026.TRANSLATION_LOOKAHEAD_SECONDS=.06;TurretSubsystem2026.ROTATION_LOOKAHEAD_SECONDS=0;
            Method sample=turret.getClass().getDeclaredMethod("aimAtPredictive",double.class,double.class,
                    double.class,double.class,double.class,double.class,double.class,double.class,double.class);
            sample.setAccessible(true);
            sample.invoke(turret,1.5,100.,0.,0.,0.,10.,0.,.1,1.);
            sample.invoke(turret,1.5,100.,0.,0.,0.,10.,0.,.1,1.02);
            double pivotVx=10,pivotVy=.15; // omega .1rad/s crossed with a 1.5in forward pivot.
            double pivotSpeed=Math.hypot(pivotVx,pivotVy);
            double softScale=Math.max(0,pivotSpeed-TurretSubsystem2026.TRANSLATION_DEADBAND_IPS)/pivotSpeed;
            check("cached lead includes pivot yaw velocity and gentle soft deadband",
                    Math.abs(turret.getTranslationLeadX()-pivotVx*softScale*.06)<1e-9
                    && Math.abs(turret.getTranslationLeadY()-pivotVy*softScale*.06)<1e-9
                    && turret.getRotationLeadDegrees()==0);
            check("logged predictive target matches actual controller target",turret.wasPredictiveAimApplied()
                    && Math.abs(turret.getPredictedAimDegrees()-controller.getTarget())<1e-9);
            sample.invoke(turret,1.5,100.,0.,0.,0.,-10.,0.,.1,1.04);
            check("lead cannot push ordinary reachable aim outside travel", !turret.wasPredictiveAimApplied()
                    && controller.isTargetReachable() && Math.abs(controller.getTarget()+90)<1e-9
                    && turret.getTranslationLeadX()==0);
            sample.invoke(turret,100.,0.,0.,0.,0.,0.,10.,.1,1.06);
            check("ordinary unreachable aim receives no prediction", !turret.wasPredictiveAimApplied()
                    && !controller.isTargetReachable() && turret.getTranslationLeadY()==0);
            TurretSubsystem2026.ENABLE_PREDICTIVE_AIM=false;
            turret.aimAtPredictive(1.5,100,0,0,0,10,0,.1);
            check("disabled prediction clears stale lead",turret.getTranslationLeadX()==0 && turret.getRotationLeadDegrees()==0
                    && turret.getFilteredVelocityX()==0);
            check("aim diagnostics add no encoder reads",reads[0]==before);
        } finally {
            configField.set(turret,originalConfig);controllerField.set(turret,originalController);
            TurretSubsystem2026.ENABLE_PREDICTIVE_AIM=enabled;
            TurretSubsystem2026.PREDICTIVE_VELOCITY_TAU_SECONDS=va;TurretSubsystem2026.PREDICTIVE_ROTATION_TAU_SECONDS=ra;
            TurretSubsystem2026.PREDICTIVE_CORRECTION_TAU_SECONDS=ca;
            TurretSubsystem2026.TRANSLATION_LOOKAHEAD_SECONDS=tl;TurretSubsystem2026.ROTATION_LOOKAHEAD_SECONDS=rl;
        }
    }

    private static RobotLogFrame2026 frame(double ms, int id, boolean active, int beams) {
        RobotLogFrame2026 f = new RobotLogFrame2026();
        f.timeMs=ms; f.sequenceId=id; f.sequenceActive=active; f.beams=beams;
        return f;
    }
    private static void eventsAndPause() {
        List<Object[]> rows = new ArrayList<>();
        MatchLogRecorder2026 recorder = new MatchLogRecorder2026((detail, values) -> {rows.add(values);return true;});
        recorder.update(frame(0,0,false,0),true,50);
        recorder.update(frame(1,1,true,1),true,50);
        check("shot start between periodic samples retained", count(rows,"SHOT_START")==1);
        check("beam edge between periodic samples retained", count(rows,"BEAM_EDGE")==1);
        recorder.update(frame(2,1,false,0),true,50);
        check("sequence end retained", count(rows,"SHOT_END")==1);
        check("no invented scored ball event", count(rows,"SCORE")==0);
        int before=rows.size();
        recorder.update(frame(100,2,true,15),false,50);
        recorder.update(frame(110,2,false,0),false,50);
        check("disabled basic stream writes nothing", before==rows.size());
        recorder.update(frame(150,2,false,0),true,50);
        check("resume event retained", count(rows,"LOG_RESUME")==2);
        recorder.update(frame(151,3,true,0),true,50);
        check("IDs continue after pause", count(rows,"SHOT_START")==2);
        MatchLogRecorder2026 firstActive = new MatchLogRecorder2026((d,v)->{rows.add(v);return true;});
        firstActive.update(frame(0,1,true,0),true,50);
        check("first-loop feed captured", count(rows,"SHOT_START")==3);
    }
    private static long count(List<Object[]> rows, String event) {
        int index = Arrays.asList(RobotLogFrame2026.HEADER).indexOf("event");
        return rows.stream().filter(r->event.equals(r[index])).count();
    }

    private static void shooterProfileEvents() {
        List<Object[]> rows=new ArrayList<>();
        MatchLogRecorder2026 recorder=new MatchLogRecorder2026((d,v)->{rows.add(v);return true;});
        RobotLogFrame2026 first=frame(0,0,false,0);
        recorder.update(first,true,1000);
        RobotLogFrame2026 startup=frame(1,0,false,0); startup.shooterPowerProfile="STARTUP";
        recorder.update(startup,true,1000);
        RobotLogFrame2026 handoff=frame(2,0,false,0); handoff.shooterPowerProfile="RUNNING";
        handoff.shooterStartupExitReason="SETTLED"; handoff.shooterStartupElapsed=.8;
        recorder.update(handoff,true,1000);
        check("startup and handoff events between samples",count(rows,"SHOOTER_PROFILE")==2);
        Object[] last=rows.get(rows.size()-1);
        check("profile state stored in basic rows",last[Arrays.asList(RobotLogFrame2026.HEADER).indexOf("shooter_power_profile")].equals("RUNNING"));
        check("profile reason stored in basic rows",last[Arrays.asList(RobotLogFrame2026.HEADER).indexOf("shooter_startup_exit_reason")].equals("SETTLED"));
    }

    private static void intakeRecoveryAndOverrideEvents() {
        List<Object[]> rows=new ArrayList<>();
        MatchLogRecorder2026 recorder=new MatchLogRecorder2026((d,v)->{rows.add(v);return true;});
        recorder.update(frame(0,0,false,15),true,1000);
        RobotLogFrame2026 recovered=frame(1,0,false,15);
        recovered.ballCount=4;recovered.ballCountRecoveryEvents=1;
        recorder.update(recovered,true,1000);
        RobotLogFrame2026 held=frame(2,0,false,15);
        held.ballCount=4;held.ballCountRecoveryEvents=1;held.intakeCapacityOverride=true;
        recorder.update(held,true,1000);
        RobotLogFrame2026 released=frame(3,0,false,15);
        released.ballCount=4;released.ballCountRecoveryEvents=1;
        recorder.update(released,true,1000);
        check("beam recovery event between periodic samples",count(rows,"BALL_COUNT_RECOVERY")==1);
        check("held and released override events",count(rows,"INTAKE_OVERRIDE")==2);
    }

    private static void experimentContextAndEvents() throws Exception {
        ShotExperimentLogContext2026 context=new ShotExperimentLogContext2026();
        context.suite="COMPARE_FEED_POWER";context.profile="TRANSFER_MILD";context.condition="COLD";
        context.runLabel="four_weights";context.batteryCondition="FRESH";
        context.trialId=2;context.attemptId=3;context.repetition=1;context.confirmedLoad=4;
        context.phase="WAITING_TO_FEED";context.initialTarget=0;context.finalTarget=3196;
        context.initialMeasured=0;context.feedDelaySeconds=2;context.trialElapsed=2.1;
        RobotLogFrame2026 f=frame(0,0,false,15);context.copyTo(f);context.trialId=99;
        check("experiment context is copied, not retained by mutable reference",f.testTrialId==2);
        Map<String,Object> columns=new HashMap<>();Object[] values=f.values("SAMPLE","");
        for(int i=0;i<values.length;i++)columns.put(RobotLogFrame2026.HEADER[i],values[i]);
        check("experiment suite schema aligned",columns.get("test_suite").equals("COMPARE_FEED_POWER"));
        check("experiment condition schema aligned",columns.get("test_condition").equals("COLD"));
        check("operator confirmed load is separate from tracked count",columns.get("test_confirmed_load").equals(4) && f.ballCount==0);
        check("experiment final target schema aligned",columns.get("test_final_target_rpm").equals(3196.0));
        check("loaded trial explicitly marks feeding enabled",columns.get("test_feed_enabled").equals(true));
        List<Object[]> rows=new ArrayList<>();
        MatchLogRecorder2026 recorder=new MatchLogRecorder2026((d,v)->{rows.add(v);return true;});
        recorder.update(f,true,1000);
        check("first observed test attempt has start event",count(rows,"TEST_TRIAL_START")==1);
        RobotLogFrame2026 feeding=frame(1,1,true,15);
        context.trialId=2;context.phase="FEEDING";context.copyTo(feeding);
        recorder.update(feeding,true,1000);
        check("feed LED cue has timestamped marker",count(rows,"TEST_FEED_CUE")==1);
        check("phase changes recorded between basic samples",count(rows,"TEST_PHASE")==2);
        context.suite="UNLOADED_STARTUP_AND_COAST";context.feedEnabled=false;context.confirmedLoad=0;
        context.phase="UNLOADED_HOLD";context.attemptId=4;
        RobotLogFrame2026 empty=frame(2,0,false,0);context.copyTo(empty);
        check("unloaded frame records empty and feed disabled",!empty.testFeedEnabled&&empty.testConfirmedLoad==0);
        List<Object[]> unloadedRows=new ArrayList<>();
        MatchLogRecorder2026 unloadedRecorder=new MatchLogRecorder2026((d,v)->{unloadedRows.add(v);return true;});
        unloadedRecorder.update(empty,true,1000);
        context.phase="COAST_CAPTURE";RobotLogFrame2026 coast=frame(3,0,false,0);context.copyTo(coast);
        unloadedRecorder.update(coast,true,1000);
        check("unloaded phases have no shot or feed cue event",count(unloadedRows,"SHOT_START")==0&&count(unloadedRows,"TEST_FEED_CUE")==0);
        check("unloaded trial still has start/phase events",count(unloadedRows,"TEST_TRIAL_START")==1&&count(unloadedRows,"TEST_PHASE")==2);
        RobotLogging2026 logging=new RobotLogging2026();
        logging.start("Test","TUNING",new ShotSequenceController2026(),false);
        logging.registerConfigurationClass(org.firstinspires.ftc.teamcode.testing.shots.ShotExperimentSettings2026.class);
        Method config=RobotLogging2026.class.getDeclaredMethod("configuration");config.setAccessible(true);
        check("experiment Panels configuration included when registered",((String)config.invoke(logging)).contains("ShotExperimentSettings2026.TARGET_RPM="));
        logging.stop();
    }

    private static void detailSwitchAvoidsMotorReads() throws Exception {
        IntakeWithSensorsSubsystem2026 intake = IntakeWithSensorsSubsystem2026.INSTANCE;
        Field intakeField=intake.getClass().getDeclaredField("intakeMotor");
        Field transferField=intake.getClass().getDeclaredField("transferMotor");
        Field feederField=intake.getClass().getDeclaredField("feederMotor");
        intakeField.setAccessible(true); transferField.setAccessible(true); feederField.setAccessible(true);
        Object originalIntake=intakeField.get(intake), originalTransfer=transferField.get(intake), originalFeeder=feederField.get(intake);
        boolean match=RobotLogging2026.ENABLE_MATCH_LOG, detail=RobotLogging2026.ENABLE_SHOT_DETAIL_LOG;
        int[] velocityReads={0}, powerReads={0};
        DcMotorEx motor=(DcMotorEx)Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class},(proxy,method,arguments)->{
                    if(method.getName().equals("getVelocity")) {velocityReads[0]++;return 1200.0;}
                    if(method.getName().equals("getPower")) {powerReads[0]++;return .5;}
                    throw new AssertionError("Unexpected hardware access: "+method.getName());
                });
        AsyncCsvWriter2026 writer=new AsyncCsvWriter2026(Files.createTempDirectory("pickles-live-flags-").toFile(),
                RobotLogFrame2026.HEADER,RobotLogging2026.DETAIL_HEADER,64,true);
        RobotLogging2026 logging=new RobotLogging2026();
        try {
            intakeField.set(intake,motor); transferField.set(intake,motor); feederField.set(intake,motor);
            logging.start("Test","TUNING",new ShotSequenceController2026(),false);
            Field writerField=RobotLogging2026.class.getDeclaredField("writer");
            Field recorderField=RobotLogging2026.class.getDeclaredField("recorder");
            writerField.setAccessible(true); recorderField.setAccessible(true);
            writerField.set(logging,writer); recorderField.set(logging,new MatchLogRecorder2026(writer::write));
            RobotLogging2026.ENABLE_MATCH_LOG=true;
            RobotLogging2026.ENABLE_SHOT_DETAIL_LOG=false;
            logging.update(null,null,"TEST","BENCH","MANUAL");
            check("basic capture adds no motor reads",velocityReads[0]==0 && powerReads[0]==0);
            RobotLogging2026.ENABLE_SHOT_DETAIL_LOG=true;
            logging.update(null,null,"TEST","BENCH","MANUAL");
            check("detail samples each motor velocity once",velocityReads[0]==3);
            check("detail samples each motor power readback once",powerReads[0]==3);
            RobotLogging2026.ENABLE_MATCH_LOG=false;
            Field nextConfig=RobotLogging2026.class.getDeclaredField("nextConfigurationNanos");
            nextConfig.setAccessible(true); nextConfig.setLong(logging,0);
            logging.update(null,null,"DETAIL_ONLY","BENCH","MANUAL");
            check("detail-only capture samples each motor once",velocityReads[0]==6 && powerReads[0]==6);
            RobotLogging2026.ENABLE_SHOT_DETAIL_LOG=false;
            RobotLogging2026.ENABLE_MATCH_LOG=false;
            logging.update(null,null,"TEST","BENCH","MANUAL");
            check("live disable stops extra reads",velocityReads[0]==6 && powerReads[0]==6);
            check("detail enabled does not start disk writer", !writer.isWorkerStarted());
            logging.stop();
            check("stop drains with both flags disabled",writer.awaitClosed(5000));
            check("live flag changes preserve captured detail",new File(writer.getDirectory(),"shot_detail.csv").isFile());
            check("live flag test has no writer errors",writer.getError().isEmpty());
            String detailText=new String(Files.readAllBytes(new File(writer.getDirectory(),"shot_detail.csv").toPath()),
                    java.nio.charset.StandardCharsets.UTF_8);
            check("detailed-only configuration retained",detailText.contains("RobotLogging2026.ENABLE_MATCH_LOG=false"));
            check("detail includes build provenance",detailText.contains("RobotLogging2026.BUILD_LABEL="));
            check("detail configuration metadata has no fabricated measurements",
                    detailText.contains(",CONFIG,") && detailText.contains(",DETAIL,"));
        } finally {
            logging.stop(); writer.close();
            intakeField.set(intake,originalIntake); transferField.set(intake,originalTransfer); feederField.set(intake,originalFeeder);
            RobotLogging2026.ENABLE_MATCH_LOG=match; RobotLogging2026.ENABLE_SHOT_DETAIL_LOG=detail;
        }
    }

    private static void configurationIncludesCalibration() throws Exception {
        ShotCalibrationTable2026.Sample[] original=ShotCalibrationTable2026.SAMPLES;
        try {
            ShotCalibrationTable2026.SAMPLES=new ShotCalibrationTable2026.Sample[]{
                    new ShotCalibrationTable2026.Sample(10,20,3100,1,-2),null};
            RobotLogging2026 logging=new RobotLogging2026();
            logging.start("Test","TUNING",new ShotSequenceController2026(),false);
            Method method=RobotLogging2026.class.getDeclaredMethod("configuration");
            method.setAccessible(true);
            String text=(String)method.invoke(logging);
            check("table interpolation settings retained",text.contains("ShotCalibrationTable2026.NEAREST_SAMPLE_COUNT="));
            check("table sample values retained",text.contains("SAMPLES[0]=10.0,20.0,3100.0,1.0,-2.0"));
            check("null table samples tolerated",text.contains("SAMPLES[1]=null"));
            check("rundown opt-in settings in config snapshot",text.contains("ShooterSubsystem2026.ENABLE_PRE_SHOT_RUNDOWN=true"));
            check("turret smoothing rollback in config snapshot",text.contains("TurretSubsystem2026.ENABLE_FEEDBACK_SMOOTHING=false"));
            check("RPM hysteresis settings in config snapshot",text.contains("Pickles2026Teleop.ENABLE_SHOOT_RPM_HYSTERESIS=true"));
            check("startup defaults in config snapshot",text.contains("ShooterSubsystem2026.ENABLE_STARTUP_PROFILE=true"));
            check("boost defaults in config snapshot",text.contains("ShotSequenceController2026.ENABLE_RAMPED_BOOST=true"));
            check("independent side curves recorded",text.contains("ShotTable.UPPER_RPM_POINTS.length=47")
                    && text.contains("ShotTable.LOWER_RPM_POINTS.length=51")
                    && text.contains("ShotTable.LOWER_RPM_POINTS[0]="));
            check("positionRPM corrections retained",text.contains("ShotTable.POSITION_RPM_TRIMS.length="+ShotTable.POSITION_RPM_TRIMS.length)&&text.contains(",33.0,2.0"));
            check("physical field trims retained",text.contains("PositionAimTable2026.FIELD_AIM_TRIMS.length=33")&&text.contains(",-2.0,2.0"));
            check("middle-high rearm setting retained",text.contains("IntakeWithSensorsSubsystem2026.MIDDLE_HIGH_CLEAR_CONFIRM_SECONDS=0.1"));
            check("hive pipeline setting retained",text.contains("HiveVisionSubsystem2026.PIPELINE_INDEX=0"));
            check("hive frame timeout retained",text.contains("HiveVisionSubsystem2026.MAX_RESULT_STALENESS_MS=250"));
            check("hive clear-view assumption retained",text.contains("HiveVisionSubsystem2026.ASSUME_CLEAR_HIVE_VIEW=false"));
            check("hive face divider retained",text.contains("HiveVisionSubsystem2026.HIVE_FACE_Y_SPLIT_INCHES=72.0"));
            logging.stop();
        } finally { ShotCalibrationTable2026.SAMPLES=original; }
    }

    private static void deferredWrites() throws Exception {
        File directory=new File(Files.createTempDirectory("pickles-deferred-").toFile(),"session");
        AsyncCsvWriter2026 writer=new AsyncCsvWriter2026(directory,new String[]{"n"},new String[]{"n"},32,true);
        writer.write(false,new Object[]{1}); writer.write(true,new Object[]{2});
        check("deferred capture creates no directory",!directory.exists());
        check("deferred capture starts no worker",!writer.isWorkerStarted());
        check("deferred capture retains all rows",writer.getQueueSize()==2 && writer.getWritten()==0);
        writer.checkpoint();
        writer.write(false,new Object[]{3});
        long deadline=System.nanoTime()+5_000_000_000L;
        while(writer.getFlushedThrough()<2 && System.nanoTime()<deadline) Thread.sleep(2);
        check("checkpoint completes",writer.getFlushedThrough()==2);
        check("checkpoint leaves later rows in memory",writer.getWritten()==2 && writer.getQueueSize()==1);
        check("checkpoint creates and flushes both files",Files.readAllLines(new File(directory,"match.csv").toPath()).size()==2
                && Files.readAllLines(new File(directory,"shot_detail.csv").toPath()).size()==2);
        writer.checkpoint();
        writer.write(true,new Object[]{4});
        writer.close();
        check("Stop drains remaining rows",writer.awaitClosed(5000) && writer.getWritten()==4);
        check("checkpoints append without overwriting",Files.readAllLines(new File(directory,"match.csv").toPath()).equals(Arrays.asList("n","1","3")));
        check("Stop flushes final detail row",Files.readAllLines(new File(directory,"shot_detail.csv").toPath()).equals(Arrays.asList("n","2","4")));
        File stoppedDirectory=new File(directory,"stop-only");
        AsyncCsvWriter2026 stopped=new AsyncCsvWriter2026(stoppedDirectory,new String[]{"n"},new String[]{"n"},16,true);
        for(int i=0;i<100;i++) stopped.write(true,new Object[]{i});
        check("memory full never starts disk writes",!stopped.isWorkerStarted() && !stoppedDirectory.exists());
        check("memory capacity remains bounded",stopped.getQueueSize()<=16 && stopped.getDroppedDetail()>0);
        check("basic capacity reserved",stopped.write(false,new Object[]{101}));
        long pending=stopped.getQueueSize();
        stopped.close();
        check("buffer-full Stop saves retained rows",stopped.awaitClosed(5000) && stopped.getWritten()==pending);
    }

    private static void checkpointPolicy() {
        LogWritePolicy2026 policy=new LogWritePolicy2026();
        double autoWindow=RobotLogging2026.AUTO_MEMORY_ONLY_SECONDS;
        double teleopWindow=RobotLogging2026.TELEOP_MEMORY_ONLY_SECONDS;
        check("auto default includes timing margin",autoWindow==35.0);
        check("teleop default includes timing margin",teleopWindow==125.0);
        check("auto window includes exact 35 seconds",policy.update(35,false,autoWindow,true,10,false,false,true,1).isEmpty());
        check("auto long-practice checkpoint starts beyond 35",policy.update(35.001,false,autoWindow,true,10,false,false,true,1).equals("LONG_PRACTICE"));
        check("practice checkpoint not every loop",policy.update(35.01,false,autoWindow,true,10,false,false,true,1).isEmpty());
        check("practice checkpoints repeat at interval",policy.update(45.01,false,autoWindow,true,10,false,false,true,1).equals("LONG_PRACTICE"));
        policy=new LogWritePolicy2026();
        check("teleop window includes exact 125 seconds",policy.update(125,false,teleopWindow,true,10,false,false,true,1).isEmpty());
        check("teleop long-practice checkpoint beyond 125",policy.update(125.001,false,teleopWindow,true,10,false,false,true,1).equals("LONG_PRACTICE"));
        policy=new LogWritePolicy2026();
        check("long-practice checkpoints can be disabled",policy.update(1000,false,30,false,10,false,false,true,1).isEmpty());
        policy.update(1,true,30,true,10,false,false,true,1);
        policy.update(2,false,30,true,10,false,false,true,1);
        check("detail alone never writes after a shot",policy.update(3,false,30,true,10,false,false,true,1).isEmpty());
        check("post-shot switch still requires practice mode",policy.update(3.1,false,30,true,10,false,true,true,1).isEmpty());
        check("practice mode alone cannot enable early writing",policy.update(3.2,false,30,true,10,true,false,true,1).isEmpty());
        check("post-shot checkpoint requires detailed capture",policy.update(3.3,false,30,true,10,true,true,false,1).isEmpty());
        check("explicit practice post-shot checkpoint",policy.update(3.4,false,30,true,10,true,true,true,1).equals("POST_SHOT_PRACTICE"));
        check("post-shot checkpoint occurs once",policy.update(3.5,false,30,true,10,true,true,true,1).isEmpty());
        policy.update(4,true,30,true,10,true,true,true,1);
        policy.update(5,false,30,true,10,true,true,true,1);
        check("post-shot delay keeps recovery tail in memory",policy.update(5.5,false,30,true,10,true,true,true,1).isEmpty());
        check("a new active shot prevents post-shot checkpoint",policy.update(6,true,30,true,10,true,true,true,1).isEmpty());
    }

    private static void writerAndErrors() throws Exception {
        File directory = Files.createTempDirectory("pickles-log-test-").toFile();
        AsyncCsvWriter2026 writer = new AsyncCsvWriter2026(directory, new String[]{"n","text"},new String[]{"n","text"},16);
        check("initial row accepted", writer.write(false,new Object[]{1,"comma, quote\" and\nnewline"}));
        long accepted=1;
        for(int i=0;i<20000;i++) if(writer.write(true,new Object[]{i,"diagnostic"})) accepted++;
        check("bounded queue",writer.getQueueSize()<=16);
        check("overload visible",writer.getDroppedDetail()>0);
        writer.close();
        check("worker drains on stop",writer.awaitClosed(5000));
        check("all accepted rows written",writer.getWritten()==accepted);
        check("all offered rows accounted",accepted+writer.getDroppedDetail()==20001);
        check("CSV special characters escaped",Files.readString(new File(directory,"match.csv").toPath()).contains("\"comma, quote\"\" and\nnewline\""));
        check("no write after stop",!writer.write(false,new Object[]{1,"late"}));
        check("normal writer no error",writer.getError().isEmpty());
        File obstruction=File.createTempFile("pickles-logging-obstruction-",".tmp");
        AsyncCsvWriter2026 failing = new AsyncCsvWriter2026(obstruction,new String[]{"x"},new String[]{"x"},16);
        failing.write(false,new Object[]{1}); failing.close();
        check("I/O failure terminates worker",failing.awaitClosed(5000));
        check("I/O failure exposed without throwing on producer",!failing.getError().isEmpty());
        AsyncCsvWriter2026 mismatch=new AsyncCsvWriter2026(new File(directory,"schema"),new String[]{"x"},new String[]{"x"},16);
        check("bad schema rejected",!mismatch.write(true,new Object[]{1,2}));
        mismatch.close(); check("schema failure drains",mismatch.awaitClosed(5000));
        check("schema error exposed",!mismatch.getError().isEmpty());
    }
    private static void check(String label,boolean condition) {
        checks++; if(!condition) throw new AssertionError(label);
    }
}

package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.geometry.Pose;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.io.File;
import java.util.ArrayDeque;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.logging.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.testing.shots.*;
import org.firstinspires.ftc.teamcode.util.ShotSpotPoseHandoff2026;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;
import static org.firstinspires.ftc.teamcode.testing.shots.AutonShotSpot2026.*;

/** Full-robot stationary practice: localization and shooting only, with no drivetrain follower. */
@TeleOp(name="Auton Shot Spot Test 2026",group="Test")
public final class AutonShotSpotTest2026 extends NextFTCOpMode {
    private ShotSpotPoseHandoff2026 incoming;
    private final ShooterSubsystem2026 shooter=ShooterSubsystem2026.INSTANCE;
    private final IntakeWithSensorsSubsystem2026 intake=IntakeWithSensorsSubsystem2026.INSTANCE;
    private final TurretSubsystem2026 turret=TurretSubsystem2026.INSTANCE;
    private final ShotSequenceController2026 shots=new ShotSequenceController2026();
    private final RobotLogging2026 logging=new RobotLogging2026();
    private final ShotExperimentLogContext2026 context=new ShotExperimentLogContext2026();
    private final ArrayDeque<String[]> events=new ArrayDeque<>();
    private Book book;
    private File settingsFile;
    private PinpointLocalizer localizer;
    private AutonShotSpotSession2026 session;
    private Pose declaredPose,pose;
    private boolean started,poseSeeded,poseUsable,previousPoseChord;
    private boolean poseConfirmationRequired;
    private boolean savedMatchLogging,savedDetailLogging,loggingScoped;
    private String saveStatus="",settingsLabel="";
    private String poseSource="MANUAL PRESET";
    private double aimX=Double.NaN,aimY=Double.NaN,fieldDirection=Double.NaN;

    public AutonShotSpotTest2026() {
        addComponents(new SubsystemComponent(shooter,intake,LEDControlSubsystem2026.INSTANCE,
                FlowerIntakeSubsystem2026.INSTANCE,turret),BulkReadComponent.INSTANCE);
    }
    @Override public void onInit() {
        validateSteps();
        if(!turret.usesTurretAim())throw new IllegalArgumentException("Shot spot test requires turret MODE=TRACKING");
        settingsFile=AppUtil.getInstance().getSettingsFile("auton-shot-spots-2026.json");
        book=AutonShotSpotStore2026.load(settingsFile,defaults(
                CloseShootingAloneWithTurret.SHOOTER_FLYWHEEL_RPM_Low,
                CloseShootingAloneWithTurret.SHOOTER_FLYWHEEL_RPM_CLOSE,
                CloseShootingAloneWithTurret.SHOOTER_FLYWHEEL_RPM_FAR));
        saveStatus=settingsFile.exists()?"Loaded saved profiles":new File(settingsFile.getPath()+".bak").exists()
                ?"Recovered saved profiles from backup":"Source defaults; not saved yet";
        incoming=GlobalRobotData.shotSpotPoseHandoff;GlobalRobotData.shotSpotPoseHandoff=null;
        if(incoming!=null) {
            book.selected=Spot.valueOf(incoming.spot);
            if(book.selected==Spot.CUSTOM) {
                Pose prior=incoming.target();book.customX=prior.getX();book.customY=prior.getY();
                book.customHeading=Math.toDegrees(prior.getHeading());
            }
        }
        CUSTOM_X=book.customX;CUSTOM_Y=book.customY;CUSTOM_HEADING_DEGREES=book.customHeading;
        // This is Pedro's production localizer, using the production Pinpoint constants.
        // No drivetrain is created, no drive powers are sent, and turret counts are never reset.
        localizer=new PinpointLocalizer(hardwareMap,Constants.localizerConstants);
        if(incoming!=null)turret.restorePracticeReference(incoming.turretReference);
        else turret.prepareTeleop();
        // Consume the old competition handoff, so a later TeleOp cannot reuse a stale pose.
        GlobalRobotData.hasAutonRun=false;GlobalRobotData.endAutonPose=null;
        GlobalRobotData.endAutonTurret2026=null;GlobalRobotData.endAutonBallCount=-1;
        shooter.stop();intake.stopAll();shots.reset();
        session=new AutonShotSpotSession2026(new Ports(),
                CloseShootingAloneWithTurret.TURRET_AIM_MAX_WAIT_SECONDS,
                ShooterSubsystem2026.STARTUP_ENTRY_MAX_RPM,
                CloseShootingAloneWithTurret.SHOOTER_SPINUP_SECONDS);
        logging.registerConfigurationClass(AutonShotSpot2026.class);
        logging.registerConfigurationClass(AutonomousShooterStartup2026.class);
        logging.registerConfigurationClass(CloseShootingAloneWithTurret.class);
        started=poseSeeded=poseUsable=previousPoseChord=false;
        chooseStartingPose();refreshLabel();
    }
    @Override public void onWaitForStart() {
        if(gamepad1.dpadLeftWasPressed())selectSpot(-1);
        if(gamepad1.dpadRightWasPressed())selectSpot(1);
        syncCustomPose();
        chooseStartingPose();
        editProfile();
        if(gamepad2.yWasPressed())save();
        localizer.update();
        showTelemetry();
    }
    private void selectSpot(int delta) {
        Spot[] spots=Spot.values();book.selected=spots[Math.floorMod(book.selected.ordinal()+delta,spots.length)];
        incoming=null;saveStatus="Unsaved selection";refreshLabel();
    }
    private void chooseStartingPose() {
        Pose nominal=book.selected.pose(book);
        if(incoming!=null&&!incoming.matches(book.selected.name(),nominal))incoming=null;
        poseConfirmationRequired=incoming!=null&&!incoming.usable();
        declaredPose=incoming!=null&&incoming.usable()?incoming.measured():nominal;
        poseSource=incoming==null?"MANUAL PRESET":incoming.source+" / "+incoming.result;
    }
    private void syncCustomPose() {
        if(book.customX!=CUSTOM_X||book.customY!=CUSTOM_Y||book.customHeading!=CUSTOM_HEADING_DEGREES)
            saveStatus="Unsaved custom pose";
        book.customX=CUSTOM_X;book.customY=CUSTOM_Y;book.customHeading=CUSTOM_HEADING_DEGREES;book.validate();
        Pose at=book.selected.pose(book);
        Pickles2026Teleop.ShotSettings goal=Pickles2026Teleop.calculateShotSettings(at);
        AutonShotSpot2026.aim(book.profile(),at,goal.aimX,goal.aimY);
    }
    private void editProfile() {
        validateSteps();
        if(started&&session.isBusy())return;
        Profile p=book.profile();boolean changed=false;
        if(gamepad2.dpadUpWasPressed()) {p.rpm=Math.min(6000,p.rpm+RPM_STEP);changed=true;}
        if(gamepad2.dpadDownWasPressed()) {p.rpm=Math.max(100,p.rpm-RPM_STEP);changed=true;}
        if(gamepad2.dpadLeftWasPressed()) {p.aimTrimDegrees=Math.max(-45,p.aimTrimDegrees-AIM_STEP_DEGREES);changed=true;}
        if(gamepad2.dpadRightWasPressed()) {p.aimTrimDegrees=Math.min(45,p.aimTrimDegrees+AIM_STEP_DEGREES);changed=true;}
        if(gamepad1.yWasPressed()) {
            p.wheelMode=p.wheelMode==WheelMode.OPENING_FROM_STOP?WheelMode.ALREADY_RUNNING:WheelMode.OPENING_FROM_STOP;changed=true;
        }
        if(gamepad1.leftBumperWasPressed()) {
            if(p.aimMode==AimMode.GOAL_POINT) {
                Pose at=started&&poseUsable?pose:book.selected.pose(book);
                Pickles2026Teleop.ShotSettings goal=Pickles2026Teleop.calculateShotSettings(at);
                p.fieldDirectionDegrees=Math.toDegrees(Math.atan2(goal.aimY-at.getY(),goal.aimX-at.getX()));
                p.aimMode=AimMode.FIELD_DIRECTION;
            } else p.aimMode=AimMode.GOAL_POINT;
            changed=true;
        }
        if(changed) {p.validate();if(started)session.setProfile(p);refreshLabel();saveStatus="Unsaved edits";
            queue("SPOT_SETTINGS_CHANGED",AutonShotSpotStore2026.describe(book));}
    }
    private void refreshLabel() {
        Profile p=book.profile();settingsLabel=book.selected+";aim="+p.aimMode+";trim_deg="+p.aimTrimDegrees
                +";rpm="+p.rpm+";timing="+p.wheelMode+";field_deg="+p.fieldDirectionDegrees;
    }
    @Override public void onStartButtonPressed() {
        syncCustomPose();chooseStartingPose();started=true;
        savedMatchLogging=RobotLogging2026.ENABLE_MATCH_LOG;savedDetailLogging=RobotLogging2026.ENABLE_SHOT_DETAIL_LOG;
        loggingScoped=true;RobotLogging2026.ENABLE_MATCH_LOG=true;
        RobotLogging2026.ENABLE_SHOT_DETAIL_LOG=ENABLE_DETAILED_TEST_LOGGING;
        logging.setExperimentContext(context);logging.start(getClass().getSimpleName(),"TUNING",shots,true);
        turret.startTeleop();FlowerIntakeSubsystem2026.INSTANCE.moveUp();
        session.start(book.profile());
        if(poseConfirmationRequired)session.stop();
        session.latchTrigger(gamepad1.right_trigger>ShotSequenceController2026.TRIGGER_THRESHOLD
                ||gamepad2.right_trigger>ShotSequenceController2026.TRIGGER_THRESHOLD);
        queue("SPOT_MANIFEST",AutonShotSpotStore2026.describe(book));
        queue("SPOT_POSE_SOURCE",poseSource+" target="+book.selected.pose(book)+" start="+declaredPose);
    }
    private void readPose() {
        localizer.update();
        poseUsable=localizer.getPinpoint().getDeviceStatus()==DeviceStatus.READY&&!localizer.isNAN();
        Pose observed=localizer.getPose();
        poseUsable=poseUsable&&Double.isFinite(observed.getX())&&Double.isFinite(observed.getY())&&Double.isFinite(observed.getHeading());
        if(poseConfirmationRequired)poseUsable=false;
        if(poseUsable&&!poseSeeded) {localizer.setPose(declaredPose.copy());poseSeeded=true;
            queue(incoming==null?"SPOT_POSE_DECLARED":"SPOT_POSE_INHERITED",declaredPose.toString());}
        pose=poseUsable&&poseSeeded?localizer.getPose():null;
    }
    @Override public void onUpdate() {
        long now=System.nanoTime();readPose();
        boolean trigger=gamepad1.right_trigger>ShotSequenceController2026.TRIGGER_THRESHOLD
                ||gamepad2.right_trigger>ShotSequenceController2026.TRIGGER_THRESHOLD;
        boolean stop=gamepad1.xWasPressed()||gamepad2.xWasPressed();
        boolean reverse=gamepad1.b||gamepad2.b;
        boolean poseChord=gamepad1.start&&gamepad1.back;
        boolean poseReset=!stop&&poseChord&&!previousPoseChord&&(!session.isBusy()||poseConfirmationRequired);
        previousPoseChord=poseChord;
        if(poseReset) {
            session.stop();incoming=null;poseConfirmationRequired=false;poseSource="MANUAL DECLARATION";
            declaredPose=book.selected.pose(book).copy();poseSeeded=false;readPose();
        }
        if(stop)session.stop();
        else {
            if(reverse&&session.isBusy())session.stop();
            editProfile();
            if(!session.isBusy()) {
                if(gamepad2.yWasPressed())save();
                if(!poseConfirmationRequired&&(gamepad1.rightBumperWasPressed()||gamepad2.rightBumperWasPressed()))session.resume();
                if(gamepad2.leftBumperWasPressed()) {
                    if(FlowerIntakeSubsystem2026.INSTANCE.getPosition()==FlowerIntakeSubsystem2026.Position.UP)
                        FlowerIntakeSubsystem2026.INSTANCE.moveDown();else FlowerIntakeSubsystem2026.INSTANCE.moveUp();
                }
                intake.updateTeleopCollectionInputs(gamepad1.aWasPressed()||gamepad2.aWasPressed(),gamepad2.a,false,reverse,false);
            }
        }
        updateAim();
        // A held trigger never queues additional volleys, including after X or an aborted feed.
        session.trigger(now,trigger,stop||reverse||poseReset||poseConfirmationRequired);
        shots.update();session.tick(now);
        context.suite="AUTON_SHOT_SPOT";context.profile=settingsLabel;
        context.runLabel=poseSource;
        context.condition=session.initialRpm()<ShooterSubsystem2026.STARTUP_ENTRY_MAX_RPM?"COLD":"ALREADY_SPINNING";
        context.phase=session.getPhase().name();context.trialId=session.trial();context.attemptId=session.trial();
        context.repetition=session.repetition();context.trialElapsed=session.elapsed(now);
        context.initialMeasured=session.initialRpm();context.finalTarget=book.profile().rpm;context.abortReason=session.result();
        logging.setShotContext(aimX,aimY,poseUsable,trigger,poseUsable&&turret.canShoot());
        logging.update(pose,null,session.getPhase().name(),settingsLabel,"MANUAL SPOT RPM");
        flushEvents();
        showTelemetry();logging.addTelemetry(telemetry);telemetry.update();
    }
    private void updateAim() {
        if(!poseUsable||pose==null)return;
        Pickles2026Teleop.ShotSettings goal=Pickles2026Teleop.calculateShotSettings(pose);
        double[] aim=AutonShotSpot2026.aim(session.aimProfile(),pose,goal.aimX,goal.aimY);
        aimX=aim[0];aimY=aim[1];fieldDirection=aim[2];
        turret.aimAt(aimX,aimY,pose.getX(),pose.getY(),pose.getHeading());
    }
    private void save() {
        try {AutonShotSpotStore2026.save(settingsFile,book);saveStatus="Saved all spot profiles";
            queue("SPOT_SETTINGS_SAVED",AutonShotSpotStore2026.describe(book));}
        catch(IllegalStateException e) {saveStatus=e.getMessage();queue("SPOT_SAVE_FAILED",saveStatus);}
    }
    private void queue(String event,String note) {if(started)events.add(new String[]{event,note});}
    private void flushEvents() {
        while(!events.isEmpty()) {String[] e=events.removeFirst();logging.event(e[0],e[1]);}
    }
    private void showTelemetry() {
        Pose at=book.selected.pose(book);Profile p=book.profile();
        telemetry.addData("Shot location",book.selected);
        telemetry.addData("Selected waypoint X / Y / heading","%.3f / %.3f / %.1f deg",at.getX(),at.getY(),Math.toDegrees(at.getHeading()));
        telemetry.addData("Pose source",poseSource);
        if(incoming!=null&&incoming.usable())telemetry.addData("Inherited measured pose",incoming.measured());
        if(poseConfirmationRequired)telemetry.addLine("MOVE DID NOT ARRIVE: shots blocked. Rerun mover from start, or place manually and Start+Back after Play.");
        telemetry.addData("RPM / raw regression","%.0f / %.0f",p.rpm,Pickles2026Teleop.regressionFlywheelRpm(at.getX(),at.getY()));
        telemetry.addData("Aim mode / trim","%s / %+.2f deg",p.aimMode,p.aimTrimDegrees);
        telemetry.addData("Timing mode",p.wheelMode);
        telemetry.addData("Pinpoint",localizer.getPinpoint().getDeviceStatus());
        if(started) {
            telemetry.addData("Trial / phase","%d / %s",session.trial(),session.getPhase());
            telemetry.addData("Repetition at these settings",session.repetition());
            telemetry.addData("RPM readiness",session.readiness());
            telemetry.addData("Measured RPM",shooter.getMeasuredFlywheelRpm());
            telemetry.addData("Turret field direction",fieldDirection);
            if(pose!=null)telemetry.addData("Actual pose",pose);
        }
        telemetry.addData("Balls / beam mask","%d / %X",intake.getBallCount(),intake.getCachedBeamMask());
        telemetry.addData("Save",saveStatus);
        turret.addTelemetry(telemetry);
        if(!started)telemetry.addLine("GP1 Dpad L/R: manual location | Y: opening/running | LB: aim mode. Play uses the displayed pose source.");
        telemetry.addLine("GP2 Dpad U/D: RPM | L/R: aim trim | Y: Save. GP1 Y: timing | LB: aim mode.");
        telemetry.addLine("A: intake (hold GP2 A override) | RT: one volley | X: stop | RB: resume | B: reverse | GP2 LB: flower.");
        if(started)telemetry.addLine("GP1 Start+Back: re-declare selected pose while idle. RPM/aim edits freeze during a requested volley.");
        else telemetry.update();
    }
    @Override public void onStop() {
        if(started&&poseSeeded&&poseUsable&&ShotSpotPoseHandoff2026.finite(pose)) {
            GlobalRobotData.shotSpotPoseHandoff=new ShotSpotPoseHandoff2026(book.selected.name(),book.selected.pose(book),pose,
                    ShotSpotPoseHandoff2026.Source.SHOT_TEST,ShotSpotPoseHandoff2026.Result.SAVED_TEST_POSE,
                    turret.getLoggingController().snapshot());
        } else if(incoming!=null&&(!started||poseConfirmationRequired))GlobalRobotData.shotSpotPoseHandoff=incoming;
        if(session!=null)session.stop();
        flushEvents();logging.stop();shooter.stop();intake.stopIntake();turret.stop();
        if(loggingScoped) {RobotLogging2026.ENABLE_MATCH_LOG=savedMatchLogging;RobotLogging2026.ENABLE_SHOT_DETAIL_LOG=savedDetailLogging;}
        super.onStop();
    }
    private final class Ports implements AutonShotSpotSession2026.Ports {
        public void spin(double rpm) {shooter.spinUp(rpm);}
        public void stopWheel() {shooter.stop();}
        public void stopCollection() {intake.stopIntake();}
        public void startFeed() {shots.start();}
        public void cancelFeed() {shots.cancel();}
        public boolean feedActive() {return shots.isActive();}
        public String endReason() {return shots.getEndReason();}
        public boolean wheelEnabled() {return shooter.isEnabled();}
        public double measuredRpm() {return shooter.getMeasuredFlywheelRpm();}
        public long sampleNanos() {return shooter.getControlSampleNanos();}
        public boolean canShoot() {return poseUsable&&turret.canShoot();}
        public boolean aligned() {return turret.isAimAligned();}
        public void event(String event,String note) {queue(event,note);}
    }
}

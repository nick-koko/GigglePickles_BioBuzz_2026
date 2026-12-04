package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathBuilder;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.List;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.GlobalRobotData;
import org.firstinspires.ftc.teamcode.logging.RobotLogging2026;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.testing.shots.*;
import org.firstinspires.ftc.teamcode.testing.shots.AutonShotSpot2026.Spot;
import org.firstinspires.ftc.teamcode.util.ShotSpotPoseHandoff2026;
import org.firstinspires.ftc.teamcode.util.TurretController2026;
import org.firstinspires.ftc.teamcode.util.AutonomousHandoff2026;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/** Known-start positioning only. Ends at the chosen shooting pose without collecting or firing. */
@Configurable
@Autonomous(name="MoveToShootingTestSpotAuto",group="Test")
public final class MoveToShootingTestSpotAuto extends NextFTCOpMode {
    public static double DRIVE_MAX_POWER=1.0;
    public static double MOVE_TIMEOUT_SECONDS=12.0;
    public static double ARRIVAL_POSITION_INCHES=1.0;
    public static double ARRIVAL_HEADING_DEGREES=3.0;
    public static double ARRIVAL_MAX_SPEED_INCHES_PER_SECOND=2.0;
    public static double ARRIVAL_MAX_YAW_DEGREES_PER_SECOND=10.0;
    public static double ARRIVAL_STABLE_SECONDS=0.15;
    private Spot selected;
    private Pose target;
    private PathChain route;
    private boolean stayAtStart,started,routeLaunched,terminalLogged;
    private GoBildaPinpointDriver pinpoint;
    private ShotSpotArrival2026 arrival;
    private final ShotSequenceController2026 noShots=new ShotSequenceController2026();
    private final RobotLogging2026 logging=new RobotLogging2026();
    private final AutonomousHandoff2026 autonHandoff=new AutonomousHandoff2026();
    private boolean handoffAtTarget;

    public MoveToShootingTestSpotAuto() {
        addComponents(new PedroComponent(Constants::createFollower),
                new SubsystemComponent(ShooterSubsystem2026.INSTANCE,IntakeWithSensorsSubsystem2026.INSTANCE,
                        LEDControlSubsystem2026.INSTANCE,FlowerIntakeSubsystem2026.INSTANCE,TurretSubsystem2026.INSTANCE),
                BulkReadComponent.INSTANCE);
    }
    @Override public void onInit() {
        autonHandoff.reset();handoffAtTarget=false;
        GlobalRobotData.shotSpotPoseHandoff=null;
        GlobalRobotData.hasAutonRun=false;GlobalRobotData.endAutonPose=null;GlobalRobotData.endAutonBallCount=-1;
        if(!Double.isFinite(DRIVE_MAX_POWER)||DRIVE_MAX_POWER<=0||DRIVE_MAX_POWER>1)
            throw new IllegalArgumentException("Positioning drive power must be in (0,1]");
        if(!TurretSubsystem2026.INSTANCE.usesTurretAim())
            throw new IllegalArgumentException("Positioning for turret shot tests requires MODE=TRACKING");
        AutonShotSpot2026.Book settings=AutonShotSpotStore2026.load(
                AppUtil.getInstance().getSettingsFile("auton-shot-spots-2026.json"),AutonShotSpot2026.defaults(
                        CloseShootingAloneWithTurret.SHOOTER_FLYWHEEL_RPM_Low,
                        CloseShootingAloneWithTurret.SHOOTER_FLYWHEEL_RPM_CLOSE,
                        CloseShootingAloneWithTurret.SHOOTER_FLYWHEEL_RPM_FAR));
        selected=settings.selected==Spot.CUSTOM?Spot.OPENING:settings.selected;
        pinpoint=hardwareMap.get(GoBildaPinpointDriver.class,Constants.localizerConstants.hardwareMapName);
        TurretSubsystem2026.INSTANCE.prepareAutonomous();
        ShooterSubsystem2026.INSTANCE.stop();IntakeWithSensorsSubsystem2026.INSTANCE.stopAll();noShots.reset();
        FlowerIntakeSubsystem2026.INSTANCE.moveUp();
        started=routeLaunched=terminalLogged=false;
        PedroComponent.follower().setStartingPose(ShotSpotMovePlan2026.start());
        rebuildRoute();logging.registerConfigurationClass(MoveToShootingTestSpotAuto.class);
    }
    private void rebuildRoute() {
        target=ShotSpotMovePlan2026.destination(selected);
        List<Path> paths=ShotSpotMovePlan2026.route(selected);stayAtStart=paths.isEmpty();
        if(!stayAtStart) {
            PathBuilder builder=PedroComponent.follower().pathBuilder();
            for(Path path:paths)builder.addPath(path);
            route=builder.build();
        }
        arrival=new ShotSpotArrival2026(target,ARRIVAL_POSITION_INCHES,ARRIVAL_HEADING_DEGREES,
                ARRIVAL_MAX_SPEED_INCHES_PER_SECOND,ARRIVAL_MAX_YAW_DEGREES_PER_SECOND,
                ARRIVAL_STABLE_SECONDS,MOVE_TIMEOUT_SECONDS);
    }
    @Override public void onWaitForStart() {
        int delta=gamepad1.dpadLeftWasPressed()?-1:gamepad1.dpadRightWasPressed()?1:0;
        if(delta!=0) {
            Spot[] spots=ShotSpotMovePlan2026.DESTINATIONS;int index=0;
            while(spots[index]!=selected)index++;
            selected=spots[Math.floorMod(index+delta,spots.length)];rebuildRoute();
        }
        telemetry.addData("Destination (Dpad L/R)",selected);
        telemetry.addData("Start",ShotSpotMovePlan2026.start());telemetry.addData("Target",target);
        telemetry.addLine("Position at the normal start before Play. Movement only; shooter/intake stay off.");
        telemetry.addLine("Far destinations use the left corridor around the hive. CUSTOM remains manual placement.");
        telemetry.addData("Pinpoint",pinpoint.getDeviceStatus());telemetry.update();
    }
    @Override public void onStartButtonPressed() {
        // Capture any Init-time arrival setting edits before the drive begins.
        rebuildRoute();
        if(!Double.isFinite(DRIVE_MAX_POWER)||DRIVE_MAX_POWER<=0||DRIVE_MAX_POWER>1)
            throw new IllegalArgumentException("Positioning drive power must be in (0,1]");
        started=true;arrival.start(System.nanoTime());
        logging.start(getClass().getSimpleName(),"AUTO",noShots,true);
    }
    private boolean localizationReady() {
        return pinpoint.getDeviceStatus()==GoBildaPinpointDriver.DeviceStatus.READY
                &&ShotSpotPoseHandoff2026.finite(PedroComponent.follower().getPose());
    }
    @Override public void onUpdate() {
        long now=System.nanoTime();boolean ready=localizationReady();
        if(!routeLaunched&&arrival.state()==ShotSpotArrival2026.State.MOVING&&ready) {
            // Reset from the physical start each run, once Pinpoint calibration is ready.
            PedroComponent.follower().setPose(ShotSpotMovePlan2026.start());
            if(stayAtStart)PedroComponent.follower().holdPoint(target);
            else PedroComponent.follower().followPath(route,DRIVE_MAX_POWER,true);
            routeLaunched=true;
        }
        Pose measured=PedroComponent.follower().getPose();
        arrival.update(now,measured,PedroComponent.follower().getVelocity().getMagnitude(),
                PedroComponent.follower().getAngularVelocity(),ready&&routeLaunched);
        if(ready&&autonHandoff.capture(measured,IntakeWithSensorsSubsystem2026.INSTANCE.getBallCount(),
                TurretSubsystem2026.INSTANCE.getLoggingController().snapshot())) {
            handoffAtTarget=arrival.state()==ShotSpotArrival2026.State.ARRIVED
                    &&arrival.atTarget(measured,PedroComponent.follower().getVelocity().getMagnitude(),
                    PedroComponent.follower().getAngularVelocity());
        }
        ShooterSubsystem2026.INSTANCE.stop();IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake();
        logging.update(measured,PedroComponent.follower(),arrival.state().name(),selected.name(),"POSITIONING ONLY / SHOOTER OFF");
        if(!terminalLogged&&(arrival.state()==ShotSpotArrival2026.State.ARRIVED||arrival.state()==ShotSpotArrival2026.State.TIMED_OUT)) {
            terminalLogged=true;
            if(arrival.state()==ShotSpotArrival2026.State.TIMED_OUT)PedroComponent.follower().breakFollowing();
            LEDControlSubsystem2026.INSTANCE.signalStageChange();
            logging.event("SHOT_SPOT_MOVE_RESULT",arrival.state()+" target="+target+" measured="+measured);
        }
        telemetry.addData("Move result",arrival.state());telemetry.addData("Destination",selected);
        telemetry.addData("Target",target);telemetry.addData("Measured pose",measured);
        if(ShotSpotPoseHandoff2026.finite(measured))telemetry.addData("Position / heading error","%.2f in / %.1f deg",
                arrival.positionError(measured),Math.toDegrees(arrival.headingError(measured)));
        telemetry.addData("Elapsed / maximum","%.1f / %.1f s",arrival.elapsed(now),MOVE_TIMEOUT_SECONDS);
        telemetry.addData("Pinpoint",pinpoint.getDeviceStatus());
        if(arrival.state()==ShotSpotArrival2026.State.ARRIVED)
            telemetry.addLine("ARRIVED: holding here. Stop, then select Auton Shot Spot Test 2026; measured pose transfers.");
        logging.addTelemetry(telemetry);telemetry.update();
    }
    @Override public void onStop() {
        if(started) {
            Pose valid=autonHandoff.getPose();
            ShotSpotPoseHandoff2026.Result result=handoffAtTarget
                    ?ShotSpotPoseHandoff2026.Result.ARRIVED:arrival.state()==ShotSpotArrival2026.State.TIMED_OUT
                    ?ShotSpotPoseHandoff2026.Result.TIMED_OUT:ShotSpotPoseHandoff2026.Result.STOPPED_EARLY;
            TurretController2026.Snapshot reference=autonHandoff.getTurret();
            GlobalRobotData.shotSpotPoseHandoff=new ShotSpotPoseHandoff2026(selected.name(),target,valid,
                    ShotSpotPoseHandoff2026.Source.MOVE_AUTO,result,reference);
            autonHandoff.publish();
            logging.event("SHOT_SPOT_POSE_HANDOFF",result+" target="+target+" measured="+valid);
        }
        PedroComponent.follower().breakFollowing();noShots.cancel();
        ShooterSubsystem2026.INSTANCE.stop();IntakeWithSensorsSubsystem2026.INSTANCE.stopIntake();
        TurretSubsystem2026.INSTANCE.stop();LEDControlSubsystem2026.INSTANCE.clearStagePulse();logging.stop();super.onStop();
    }
}

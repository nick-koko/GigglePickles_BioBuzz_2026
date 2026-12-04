package org.firstinspires.ftc.teamcode.testing.shots;

import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.Path;
import java.util.ArrayList;
import java.util.List;
import static org.firstinspires.ftc.teamcode.testing.shots.AutonShotSpot2026.*;

/** Start-to-preset routes only. No arbitrary-position or arbitrary-custom-point navigation. */
public final class ShotSpotMovePlan2026 {
    private ShotSpotMovePlan2026() { }
    public static final Spot[] DESTINATIONS={Spot.OPENING,Spot.FAR_SHOT,Spot.FAR_FLOWER,Spot.CLOSE_SHOT};
    public static final double FAR_HOLD_END=.6752,FAR_TURN_END=.8376,FLOWER_TURN_END=.5;
    public static Pose start() {return new Pose(Spot.OPENING.x,Spot.OPENING.y,Math.toRadians(Spot.OPENING.heading));}
    public static Pose destination(Spot spot) {
        if(spot==null||spot==Spot.CUSTOM)throw new IllegalArgumentException("Positioning auto supports the four known shooting spots; CUSTOM is manual placement");
        return new Pose(spot.x,spot.y,Math.toRadians(spot.heading));
    }
    public static List<Path> route(Spot spot) {
        Pose end=destination(spot);List<Path> paths=new ArrayList<>();
        if(spot==Spot.OPENING)return paths;
        if(spot==Spot.CLOSE_SHOT) {
            Path close=new Path(new BezierLine(start(),end));close.setLinearHeadingInterpolation(start().getHeading(),end.getHeading());
            paths.add(close);return paths;
        }
        Pose far=destination(Spot.FAR_SHOT);
        // Shortcut to the competition garden-to-far corridor, keeping its field-side
        // controls and heading phases but starting directly at the normal start.
        Path toFar=new Path(new BezierCurve(start(),new Pose(35,20),new Pose(35,85),far));
        double rear=Math.toRadians(270),shoot=Math.toRadians(125);
        toFar.setHeadingInterpolation(HeadingInterpolator.piecewise(
                new HeadingInterpolator.PiecewiseNode(0,FAR_HOLD_END,HeadingInterpolator.linear(rear,rear)),
                new HeadingInterpolator.PiecewiseNode(FAR_HOLD_END,FAR_TURN_END,HeadingInterpolator.linear(rear,shoot)),
                new HeadingInterpolator.PiecewiseNode(FAR_TURN_END,1,HeadingInterpolator.linear(shoot,shoot))));
        paths.add(toFar);
        if(spot==Spot.FAR_FLOWER) {
            Path flower=new Path(new BezierCurve(far,new Pose(46.8042,101.17),end));
            flower.setHeadingInterpolation(HeadingInterpolator.piecewise(
                    new HeadingInterpolator.PiecewiseNode(0,FLOWER_TURN_END,HeadingInterpolator.linear(far.getHeading(),end.getHeading())),
                    new HeadingInterpolator.PiecewiseNode(FLOWER_TURN_END,1,HeadingInterpolator.constant(end.getHeading()))));
            paths.add(flower);
        }
        return paths;
    }
}

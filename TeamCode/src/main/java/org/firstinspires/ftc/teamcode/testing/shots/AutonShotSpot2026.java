package org.firstinspires.ftc.teamcode.testing.shots;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import java.util.LinkedHashMap;
import java.util.Map;

/** Practice-only endpoint settings. Never writes competition configuration. */
@Configurable
public final class AutonShotSpot2026 {
    private AutonShotSpot2026() { }
    public enum Spot {
        OPENING(54.178,7.7849,270), FAR_SHOT(35,120,125),
        FAR_FLOWER(45.716,128.8,90), CLOSE_SHOT(42.924,14.3419,247), CUSTOM(54.178,7.7849,270);
        public final double x,y,heading;
        Spot(double x,double y,double heading) {this.x=x;this.y=y;this.heading=heading;}
        public Pose pose(Book book) {return this==CUSTOM
                ?new Pose(book.customX,book.customY,Math.toRadians(book.customHeading))
                :new Pose(x,y,Math.toRadians(heading));}
    }
    public enum AimMode { GOAL_POINT, FIELD_DIRECTION }
    public enum WheelMode { OPENING_FROM_STOP, ALREADY_RUNNING }
    public static double RPM_STEP = 25;
    public static double AIM_STEP_DEGREES = 0.25;
    public static double CUSTOM_X = 54.178;
    public static double CUSTOM_Y = 7.7849;
    public static double CUSTOM_HEADING_DEGREES = 270;
    public static boolean ENABLE_DETAILED_TEST_LOGGING = true;

    public static final class Profile {
        public double rpm,aimTrimDegrees,fieldDirectionDegrees;
        public AimMode aimMode=AimMode.GOAL_POINT;
        public WheelMode wheelMode=WheelMode.ALREADY_RUNNING;
        public Profile copy() {
            Profile p=new Profile();p.rpm=rpm;p.aimTrimDegrees=aimTrimDegrees;
            p.fieldDirectionDegrees=fieldDirectionDegrees;p.aimMode=aimMode;p.wheelMode=wheelMode;return p;
        }
        public void validate() {
            if(!Double.isFinite(rpm)||rpm<=0||rpm>6000||!Double.isFinite(aimTrimDegrees)
                    ||Math.abs(aimTrimDegrees)>45||!Double.isFinite(fieldDirectionDegrees)||aimMode==null||wheelMode==null)
                throw new IllegalArgumentException("Invalid saved shot RPM, aim or timing mode");
        }
    }
    public static final class Book {
        public int version=1;
        public Spot selected=Spot.OPENING;
        public double customX=54.178,customY=7.7849,customHeading=270;
        public Map<String,Profile> profiles=new LinkedHashMap<>();
        public Profile profile() {return profiles.get(selected.name());}
        public void validate() {
            if(version!=1||selected==null||profiles==null||profiles.size()!=Spot.values().length
                    ||!Double.isFinite(customX)||!Double.isFinite(customY)||!Double.isFinite(customHeading))
                throw new IllegalArgumentException("Invalid shot-spot settings file or custom pose");
            for(Spot s:Spot.values()) {
                if(!profiles.containsKey(s.name())||profiles.get(s.name())==null)
                    throw new IllegalArgumentException("Missing saved shot profile: "+s);
                profiles.get(s.name()).validate();
            }
        }
    }
    public static Book defaults(double openingRpm,double closeRpm,double farRpm) {
        Book b=new Book();
        for(Spot s:Spot.values()) {
            Profile p=new Profile();p.rpm=s==Spot.OPENING||s==Spot.CUSTOM?openingRpm:s==Spot.CLOSE_SHOT?closeRpm:farRpm;
            if(s==Spot.OPENING)p.wheelMode=WheelMode.OPENING_FROM_STOP;
            // FIELD_DIRECTION is captured from the current target when first selected.
            b.profiles.put(s.name(),p);
        }
        b.validate();return b;
    }
    public static double wrap(double angle) {return (angle%360+540)%360-180;}
    /** Virtual aim point preserves the goal distance while applying angular trim. */
    public static double[] aim(Profile p,Pose pose,double goalX,double goalY) {
        p.validate();
        double dx=goalX-pose.getX(),dy=goalY-pose.getY(),distance=Math.hypot(dx,dy);
        if(!Double.isFinite(distance)||distance<.01||!Double.isFinite(pose.getHeading()))
            throw new IllegalArgumentException("Shot pose and target must be finite and distinct");
        double nominal=Math.toDegrees(Math.atan2(dy,dx));
        double bearing=(p.aimMode==AimMode.GOAL_POINT?nominal:p.fieldDirectionDegrees)+p.aimTrimDegrees;
        return new double[]{pose.getX()+distance*Math.cos(Math.toRadians(bearing)),
                pose.getY()+distance*Math.sin(Math.toRadians(bearing)),wrap(bearing)};
    }
    public static void validateSteps() {
        if(!Double.isFinite(RPM_STEP)||RPM_STEP<=0||!Double.isFinite(AIM_STEP_DEGREES)||AIM_STEP_DEGREES<=0)
            throw new IllegalArgumentException("Shot tuning increments must be finite and positive");
    }
}

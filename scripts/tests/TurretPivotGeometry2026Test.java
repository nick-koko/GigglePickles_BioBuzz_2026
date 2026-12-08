import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem2026;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
public final class TurretPivotGeometry2026Test {
    private static int checks;
    public static void main(String[] args) {
        if(!TurretSubsystem2026.ENABLE_PIVOT_COMPENSATION)throw new AssertionError("Pivot compensation must default enabled");
        TurretSubsystem2026.ENABLE_PIVOT_COMPENSATION=false;
        for(int degrees=0;degrees<360;degrees+=15){double h=Math.toRadians(degrees);
            close("disabled X uses Pedro origin",10,TurretSubsystem2026.pivotFieldX(10,h));
            close("disabled Y uses Pedro origin",20,TurretSubsystem2026.pivotFieldY(20,h));
            close("disabled bearing",Math.atan2(40,50),TurretSubsystem2026.fieldBearingRadians(60,60,10,20,h));}
        TurretSubsystem2026.ENABLE_PIVOT_COMPENSATION=true;
        double f=Constants.TURRET_PIVOT_FORWARD_OF_WHEELBASE_CENTER_INCHES;
        close("measured pivot is 1.5 inches forward",1.5,f);
        double[][] poses={{0,11.5,20},{90,10,21.5},{180,8.5,20},{270,10,18.5},{-180,8.5,20}};
        for(double[] p:poses){double h=Math.toRadians(p[0]);close("heading pivot X",p[1],TurretSubsystem2026.pivotFieldX(10,h));close("heading pivot Y",p[2],TurretSubsystem2026.pivotFieldY(20,h));
            close("bearing originates at physical turret",Math.atan2(60-p[2],60-p[1]),TurretSubsystem2026.fieldBearingRadians(60,60,10,20,h));}
        close("zero heading matches field axes",0,TurretSubsystem2026.fieldBearingRadians(50,20,10,20,0));
        TurretSubsystem2026.ENABLE_PIVOT_COMPENSATION=true;
        System.out.println("Passed "+checks+" turret-pivot geometry checks.");
    }
    private static void close(String name,double a,double b){checks++;if(Math.abs(a-b)>1e-9)throw new AssertionError(name+": "+a+" != "+b);}
}

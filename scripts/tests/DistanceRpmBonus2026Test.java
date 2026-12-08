import org.firstinspires.ftc.teamcode.subsystems.shot.ShotTable;
public final class DistanceRpmBonus2026Test {
    public static void main(String[] args) {
        if(ShotTable.DISTANCE_RPM_BONUS_START_INCHES!=60 || ShotTable.DISTANCE_RPM_BONUS!=45
                || ShotTable.ADDITIONAL_RPM_BONUS_START_INCHES!=57 || ShotTable.ADDITIONAL_RPM_BONUS!=0)
            throw new AssertionError("Production distance bonus defaults");
        int checks=0;
        for(double d:new double[]{0,56.9999,57,57.0001,59,60,60.0001,80,100}) {
            ShotTable.Solution actual=ShotTable.lookupDistance(d);
            ShotTable.ADDITIONAL_RPM_BONUS=0;ShotTable.DISTANCE_RPM_BONUS=0;
            ShotTable.Solution base=ShotTable.lookupDistance(d);
            ShotTable.ADDITIONAL_RPM_BONUS=0;ShotTable.DISTANCE_RPM_BONUS=45;
            double expected=d>60?45:0;
            if(Math.abs(actual.flywheelRpm-base.flywheelRpm-expected)>1e-8)throw new AssertionError("Bonus at "+d);
            if(actual.intakePower!=base.intakePower||actual.transferPower!=base.transferPower||actual.feederPower!=base.feederPower)
                throw new AssertionError("Bonus changed feed powers");
            checks+=2;
        }
        System.out.println("Passed "+checks+" distance bonus boundary checks.");
    }
}

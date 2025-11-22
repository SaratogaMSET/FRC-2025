import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class AlgaeClawIOSim implements AlgaeClawIO {
    private FlywheelSim sim =
        new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                DCMotor.getFalcon500(1), Claw.CLAW_MOI, Claw,CLAW_GEARING),
            DCMotor.getFalcon500(1));
}
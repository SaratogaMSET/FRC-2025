package frc.robot.subsystems.Algae.AlgaeClaw;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants.AlgaeConstants.AlgaeClaw;

public class AlgaeClawIOSim implements AlgaeClawIO {
    private FlywheelSim sim =
        new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                DCMotor.getFalcon500(1), AlgaeClaw.CLAW_MOI, AlgaeClaw.CLAW_GEARING),
            DCMotor.getFalcon500(1));
}
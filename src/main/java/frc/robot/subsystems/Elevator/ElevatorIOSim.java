package frc.robot.subsystems.Elevator;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import frc.robot.Constants.ElevatorConstants;

public class ElevatorIOSim implements ElevatorIO {
  ElevatorSim sim =
      new ElevatorSim(
          DCMotor.getFalcon500(2),
          ElevatorConstants.kMotorGearing,
          ElevatorConstants.carriageMassKg,
          ElevatorConstants.drumRadiusMeters,
          0.0,
          ElevatorConstants.HARD_LIMIT_HEIGHT,
          true,
          0);

  double voltage1 = 0.0;
  double voltage2 = 0.0;

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.elevatorAppliedVolts = new double[] {voltage1, voltage2};
    inputs.elevatorCurrentAmpsStator =
        new double[] {sim.getCurrentDrawAmps(), sim.getCurrentDrawAmps()};
    inputs.carriagePositionMeters = new double[] {sim.getPositionMeters(), sim.getPositionMeters()};
    inputs.elevatorVelocityMetersPerSec =
        new double[] {sim.getVelocityMetersPerSecond(), sim.getVelocityMetersPerSecond()};
    inputs.heightLimitTriggered = sim.hasHitUpperLimit();
    sim.update(0.02);
  }

  @Override
  public void setDesiredHeight(double desiredHeight) {
    sim.setState(
        desiredHeight, 0.0); // TODO: is this to reset the height? Then call the function that
  }

  @Override
  public void setVoltage(double voltage1, double voltage2) {
    this.voltage1 = voltage1;
    this.voltage2 = voltage2;
    sim.setInputVoltage(voltage1);
  }

  @Override
  public void resetLeftEncoder() {
    sim.setState(0.0, 0.0);
  }

  @Override
  public void resetRightEncoder() {
    sim.setState(0.0, 0.0);
  }
}

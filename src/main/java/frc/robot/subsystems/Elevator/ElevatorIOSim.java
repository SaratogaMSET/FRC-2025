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
          -1,
          ElevatorConstants.HARD_LIMIT_HEIGHT,
          true,
          0);

  double voltage1 = 0.0;
  double voltage2 = 0.0;

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.positionMeters = sim.getPositionMeters();
    inputs.velocityMetersPerSec = sim.getVelocityMetersPerSecond();

    inputs.appliedVolts = voltage1;
    inputs.torqueCurrentAmps = sim.getCurrentDrawAmps();
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();
    inputs.tempCelsius = 0;

    inputs.followerAppliedVolts = voltage1;
    inputs.followerTorqueCurrentAmps = sim.getCurrentDrawAmps();
    inputs.followerSupplyCurrentAmps = sim.getCurrentDrawAmps();
    inputs.followerTempCelsius = 0.0;

    sim.update(0.02);
  }

  @Override
  public void setVoltage(double voltage1) {
    this.voltage1 = voltage1;
    this.voltage2 = voltage1;
    sim.setInputVoltage(voltage1);
  }

  public void setTorqueAmps(double current) {
    // System.out.println("setTorqueAmps not implemented " + current);
  }

  @Override
  public void resetEncoder() {
    sim.setState(0.0, 0.0);
  }
}

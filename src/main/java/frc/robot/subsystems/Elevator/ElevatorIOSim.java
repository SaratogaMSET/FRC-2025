package frc.robot.subsystems.Elevator;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.simulation.DoubleSolenoidSim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import frc.robot.Constants;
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

  public DoubleSolenoidSim gearboxPiston =
      new DoubleSolenoidSim(
          Constants.Hang.MODULE,
          PneumaticsModuleType.REVPH,
          Constants.Hang.FWD_SOLENOID_PORT,
          Constants.Hang.REV_SOLENOID_PORT);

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

    inputs.gearboxPistonValue = gearboxPiston.get();

    sim.update(0.02);
  }

  @Override
  public void setVoltage(double voltage1) {
    this.voltage1 = voltage1;
    this.voltage2 = voltage1;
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

  @Override
  public void setGearboxPistonState(Value value) {
    gearboxPiston.set(value);
  }
}

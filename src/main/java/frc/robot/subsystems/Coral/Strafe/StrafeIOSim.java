package frc.robot.subsystems.Coral.Strafe;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;

public class StrafeIOSim implements StrafeIO {
  ElevatorSim strafeSim =
      new ElevatorSim(
          DCMotor.getFalcon500(1),
          CoralStrafeConstants.K_MOTOR_GEARING,
          CoralStrafeConstants.CARRIAGE_MASS_KG,
          CoralStrafeConstants.DRUM_RADIUS_METERS,
          CoralStrafeConstants.MIN_HEIGHT,
          CoralStrafeConstants.MAX_HEIGHT,
          false,
          0);

  @Override
  public void updateInputs(StrafeIOInputs inputs) {
    strafeSim.update(0.02);
    inputs.meters = strafeSim.getPositionMeters();
    inputs.metersPerSec = strafeSim.getVelocityMetersPerSecond();
    inputs.voltage = strafeSim.getInput(0);
    inputs.torqueCurrent = strafeSim.getCurrentDrawAmps();
    inputs.supplyCurrent = strafeSim.getCurrentDrawAmps();
  }

  @Override
  public void setVoltage(double voltage) {
    strafeSim.setInputVoltage(voltage);
  }
}

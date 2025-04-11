package frc.robot.subsystems.Hang;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.HangConstants;

public class HangIOSim implements HangIO {

  SingleJointedArmSim hangSim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          HangConstants.K_MOTOR_GEARING,
          HangConstants.JKG_METERS_SQUARED,
          HangConstants.SIM_LENGTH,
          HangConstants.MIN_ANGLE,
          HangConstants.MAX_ANGLE,
          false,
          Units.degreesToRadians(90));

  public HangIOSim() {}

  public void updateInputs(HangIOInputs inputs) {
    hangSim.update(0.02);
    inputs.voltage = hangSim.getInput(0);
    inputs.torqueCurrent = hangSim.getCurrentDrawAmps();
    inputs.supplyCurrent = hangSim.getCurrentDrawAmps();
    inputs.radians = hangSim.getAngleRads();
    inputs.radiansVelocity = hangSim.getVelocityRadPerSec();
  }

  public void setVoltage(double voltage) {
    hangSim.setInputVoltage(voltage);
  }

  public void setAmps(double amps) {}

  public void setBrakeMode(boolean enabled) {}

  public void stop() {
    hangSim.setInputVoltage(0);
  }

  @Override
  public void resetEncoder() {
    hangSim.setState(0.0, 0.0);
  }
}

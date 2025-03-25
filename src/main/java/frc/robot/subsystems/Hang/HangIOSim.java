package frc.robot.subsystems.Hang;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.ClimberConstants;

public class HangIOSim implements HangIO {
  SingleJointedArmSim climbSim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          ClimberConstants.K_MOTOR_GEARING,
          ClimberConstants.JKG_METERS_SQUARED,
          ClimberConstants.CLIMB_LENGTH,
          ClimberConstants.MIN_ANGLE,
          ClimberConstants.MAX_ANGLE,
          true,
          Units.degreesToRadians(90));

  @Override
  public void updateInputs(ClimbIOInputs inputs) {
    climbSim.update(0.02);
    inputs.climbRad = climbSim.getAngleRads();
    inputs.climbRadPerSec = climbSim.getVelocityRadPerSec();
    inputs.climbVoltage = climbSim.getInput(0);
    inputs.climbTorqueCurrent = climbSim.getCurrentDrawAmps();
    inputs.climbSupplyCurrent = climbSim.getCurrentDrawAmps();
  }

  @Override
  public void setVoltage(double voltage) {
    // setting voltage for simulation
    climbSim.setInputVoltage(voltage);
  }
}

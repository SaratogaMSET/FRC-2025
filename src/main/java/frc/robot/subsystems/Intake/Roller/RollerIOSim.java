package frc.robot.subsystems.Intake.Roller;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants.RollerConstants;

public class RollerIOSim implements RollerIO {
  private double lowerVoltage = 0.0;
  private double upperVoltage = 0.0;

  private DCMotorSim upperSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(
              DCMotor.getFalcon500(1),
              RollerConstants.UPPER_MOTOR_JKG_METERS_SQUARED,
              RollerConstants.K_UPPER_MOTOR_GEARING),
          DCMotor.getFalcon500(1));

  public RollerIOSim() {}

  @Override
  public void updateInputs(RollerIOInputs inputs) {
    inputs.lowerVoltage = lowerVoltage;
    inputs.upperVoltage = upperVoltage;
    inputs.upperCurrent = upperSim.getCurrentDrawAmps();
  }

  @Override
  public void setLowerVoltage(double voltage) {
    lowerVoltage = voltage;
  }

  @Override
  public void setUpperVoltage(double voltage) {
    upperVoltage = voltage;
    upperSim.setInputVoltage(voltage);
  }
}

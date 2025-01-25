package frc.robot.subsystems.Intake.Roller;

public class RollerIOSim implements RollerIO {
  private double lowerVoltage = 0.0;
  private double upperVoltage = 0.0;

  public RollerIOSim() {}

  @Override
  public void updateInputs(RollerIOInputs inputs) {
    inputs.lowerVoltage = lowerVoltage;
    inputs.upperVoltage = upperVoltage;
  }

  @Override
  public void setLowerVoltage(double voltage) {
    lowerVoltage = voltage;
  }

  @Override
  public void setUpperVoltage(double voltage) {
    upperVoltage = voltage;
  }
}

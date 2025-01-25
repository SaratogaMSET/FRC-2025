package frc.robot.subsystems.Intake.Roller;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Roller extends SubsystemBase {
  private final RollerIO io;
  private final RollerIOInputsAutoLogged inputs = new RollerIOInputsAutoLogged();

  public Roller(RollerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
  }

  public boolean getGroundIntakeIR() {
    return inputs.groundIntakeIR;
  }

  public void setLowerVoltage(double voltage) {
    io.setLowerVoltage(voltage);
  }

  public void setUpperVoltage(double voltage) {
    io.setUpperVoltage(voltage);
  }
}

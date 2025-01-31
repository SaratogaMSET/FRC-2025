package frc.robot.subsystems.Intake.Roller;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Roller extends SubsystemBase {
  private final RollerIO io;
  private final RollerIOInputsAutoLogged inputs = new RollerIOInputsAutoLogged();

  public Roller(RollerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Roller", inputs);
    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/RollerCommand", this.getCurrentCommand().getName());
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

  public Command defaultCommand() {
    return this.run(
            () -> {
              setLowerVoltage(0);
              setUpperVoltage(0);
            })
        .withName("Default Command");
  }

  public Command setVoltage(double voltage) {
    return this.run(
            () -> {
              setLowerVoltage(voltage);
              setUpperVoltage(voltage);
            })
        .withName("Set Voltage Command");
  }
}

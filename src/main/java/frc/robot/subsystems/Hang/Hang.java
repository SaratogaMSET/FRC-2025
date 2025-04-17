package frc.robot.subsystems.Hang;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.commands.Hang.HangCommand;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Hang extends SubsystemBase {
  private final HangIO io;
  private final HangIOInputsAutoLogged inputs = new HangIOInputsAutoLogged();

  private final Alert hangDisconnectedAlert;

  public static final double HANG_VOLTAGE = 6.0;
  public static final double HANG_HOLD_VOLTAGE = 0.85;
  public static final double HANG_RESET_VOLTAGE = -1.0;

  private static final LoggedTunableNumber HANG_RADIAN_OFFSET =
      new LoggedTunableNumber("Hang/Hang Movement Radians", 28);

  public Hang(HangIO io) {
    this.io = io;
    hangDisconnectedAlert = new Alert("Hang motor disconnected.", Alert.AlertType.kError);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hang", inputs);
    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/HangCommand", this.getCurrentCommand().getName());

    RobotState.getInstance().setHangAngleRads(inputs.radians);
    hangDisconnectedAlert.set(!inputs.connected);
  }

  public double getAngleRads() {
    return inputs.radians;
  }

  public void setBrakeMode(boolean enabled) {
    io.setBrakeMode(enabled);
  }

  public Command resetEncoder() {
    return this.runOnce(io::resetEncoder);
  }

  public void setVoltage(double voltage) {
    io.setVoltage(voltage);
  }

  public Command setVoltageState(double voltage) {
    return this.run(() -> io.setVoltage(voltage)).withName("Set Voltage");
  }

  public Command setVoltageUntilInterrupt(double voltage) {
    return setVoltageState(voltage)
        .finallyDo(() -> io.setVoltage(0))
        .withName("Set Voltage Until Interrupt");
  }

  public Command setAmps(double amps) {
    return this.run(() -> io.setAmps(amps));
  }

  public Command stop() {
    return this.runOnce(() -> io.stop());
  }

  public Command hang() {
    return new HangCommand(this, HANG_RADIAN_OFFSET.get());
  }
}

package frc.robot.subsystems.Hang;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Hang extends SubsystemBase {
  private final HangIO io;
  private final HangIOInputsAutoLogged inputs = new HangIOInputsAutoLogged();

  private final Alert hangDisconnectedAlert;

  public static final double HANG_VOLTAGE = 3.0;
  public static final double HANG_RESET_VOLTAGE = -1.0;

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
    hangDisconnectedAlert.set(!inputs.connected);
  }

  public void setBrakeMode(boolean enabled) {
    io.setBrakeMode(enabled);
  }

  public Command resetEncoder() {
    return this.runOnce(io::resetEncoder);
  }

  public Command setVoltage(double voltage) {
    return this.run(() -> io.setVoltage(voltage)).withName("Set Voltage");
  }

  public Command setVoltageUntilInterrupt(double voltage) {
    return setVoltage(voltage)
        .finallyDo(() -> io.setVoltage(0))
        .withName("Set Voltage Until Interrupt");
  }

  public Command setAmps(double amps) {
    return this.run(() -> io.setAmps(amps));
  }

  public Command stop() {
    return this.runOnce(() -> io.stop());
  }
}

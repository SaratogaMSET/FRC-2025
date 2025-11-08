package frc.robot.subsystems.Intake.Roller;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

public class Roller extends SubsystemBase {
  private final RollerIO io;
  private final RollerIOInputsAutoLogged inputs = new RollerIOInputsAutoLogged();

  public static final double INTAKE_VOLTAGE = 7;
  public static final double INTAKE_FEEDER_VOLTAGE = 5.75;
  public static final double MICKEY_MOUSE_VOLTAGE = 3.5;
  public static final double MICKY_MOUSE_HOLD_CURRENT = 10;
  public static final double HAND_OFF_CLAW = -5.5;
  public static final double INTAKE_CLAW_GRAB = -2;
  public static final double FEEDER_ROLLER_DIAMETER_METERS = Units.inchesToMeters(4);
  public static final double INTAKE_ROLLER_DIAMETER_METERS = Units.inchesToMeters(4);

  private final Alert intakeDisconnectedAlert;
  private final Alert feederDisconnectedAlert;

  public Roller(RollerIO io) {
    this.io = io;
    intakeDisconnectedAlert = new Alert("Intake motor disconnected.", Alert.AlertType.kError);
    feederDisconnectedAlert = new Alert("Feeder motor disconnected.", Alert.AlertType.kError);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Roller", inputs);

    /* For visualizer. Delete for robot */
    RobotState.getInstance().setCoralFeederRollerRadsPerSec(inputs.angVelocityFeederRadsPerSec);
    RobotState.getInstance().setMickeyLimitSwitch(getMickeyLimitSwitch());

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/RollerCommand", this.getCurrentCommand().getName());

    intakeDisconnectedAlert.set(!inputs.intakeConnected);
    feederDisconnectedAlert.set(!inputs.feederConnected);
  }

  public Runnable setIntakeVoltage(double voltage) {
    io.setIntakeVoltage(voltage);
    return null;
  }

  public void setFeederVoltage(double voltage) {
    io.setFeederVoltage(voltage);
  }

  public Command setFeederCurrent(double amps) {
    return this.run(() -> io.setFeederAmps(amps));
  }

  public boolean getMickeyLimitSwitch() {
    return inputs.mickyMouseLimitSwitch;
  }

  public Command setIntakeMode(boolean brake) {
    return this.run(() -> io.setIntakeMode(brake));
  }

  public Command setVoltage(double voltage) {
    return this.run(
            () -> {
              setIntakeVoltage(voltage);
              setFeederVoltage(voltage);
            })
        .withName("Set Voltage Command");
  }

  public Command setVoltage(double voltageIntake, double voltageFeeder) {
    return this.run(
            () -> {
              setIntakeVoltage(voltageIntake);
              setFeederVoltage(voltageFeeder);
            })
        .withName("Set Voltage Command");
  }

  public Command setVoltageUntilInterrupt(double voltageIntake, double voltageFeeder) {
    return setVoltage(voltageIntake, voltageFeeder)
        .finallyDo(
            () -> {
              setIntakeVoltage(0);
              setFeederVoltage(0);
            })
        .withName("Set Voltage Until Interrupt Command");
  }


}

package frc.robot.subsystems.Intake.Roller;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Roller extends SubsystemBase {
  private final RollerIO io;
  private final RollerIOInputsAutoLogged inputs = new RollerIOInputsAutoLogged();

  public static final double INTAKE_VOLTAGE = 4;
  public static final double INTAKE_FEEDER_VOLTAGE = 4;
  public static final double MICKEY_MOUSE_VOLTAGE = 3;
  public static final double MICKY_MOUSE_HOLD_CURRENT = 10;
  public static final double INTAKE_BLIPS = -3.5;
  public static final double HAND_OFF_CLAW = -3;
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

  private static final LoggedTunableNumber INTAKE_VOLTAGE_ARB =
      new LoggedTunableNumber("Roller/Intake Arbitary Voltage", 6);
  private static final LoggedTunableNumber FEEDER_VOLTAGE_ARB =
      new LoggedTunableNumber("Roller/Feeder Arbitary Voltage", 6);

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

  public void setIntakeVoltage(double voltage) { // TODO rename to ground and feeder
    io.setIntakeVoltage(voltage);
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

  @AutoLogOutput(key = "Roller/MickyMouseIsCurrentSpiked?")
  public boolean isCurrentSpike() {
    return inputs.feederSupplyCurrent > 20 && inputs.feederTorqueCurrent > 95 && Robot.isReal();
  }

  public boolean groundCurrentSpike() {
    return inputs.intakeSupplyCurrent > 25
        && EqualsUtil.epsilonEquals(inputs.angVelocityIntakeRadsPerSec, 0, 0.1)
        && Robot.isReal();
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

  // TODO: rename these variables bruh
  public Command setVoltage(double voltageIntake, double voltageFeeder) {
    return this.run(
            () -> {
              setIntakeVoltage(voltageIntake);
              setFeederVoltage(voltageFeeder);
            })
        .withName("Set Voltage Command");
  }

  public Command setTestVoltage() {
    return this.run(
            () -> {
              setIntakeVoltage(INTAKE_VOLTAGE_ARB.get());
              setFeederVoltage(FEEDER_VOLTAGE_ARB.get());
            })
        .withName("Set Test Voltage Command");
  }

  public Command groundIntakeLoop() {
    return new SequentialCommandGroup(
            setVoltage(INTAKE_VOLTAGE).until(() -> groundCurrentSpike()),
            setVoltage(INTAKE_BLIPS, INTAKE_VOLTAGE))
        .withTimeout(0.1)
        .repeatedly();
  }
}

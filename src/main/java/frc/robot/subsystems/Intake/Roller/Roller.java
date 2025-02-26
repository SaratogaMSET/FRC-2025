package frc.robot.subsystems.Intake.Roller;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.RobotState;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Roller extends SubsystemBase {
  private final RollerIO io;
  private final RollerIOInputsAutoLogged inputs = new RollerIOInputsAutoLogged();

  public static final double INTAKE_VOLTAGE = 4;
  public static final double MICKEY_MOUSE_VOLTAGE = 2;
  public static final double HAND_OFF_CLAW = -3;
  public static final double FEEDER_ROLLER_DIAMETER_METERS = Units.inchesToMeters(4);
  public static final double INTAKE_ROLLER_DIAMETER_METERS = Units.inchesToMeters(4);

  public Roller(RollerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Roller", inputs);

    /* For visualizer. Delete for robot */
    RobotState.getInstance().setCoralFeederRollerRadsPerSecond(inputs.angVelocityFeederRadsPerSec);

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/RollerCommand", this.getCurrentCommand().getName());
  }

  public boolean getGroundIntakeIR() {
    return inputs.groundIntakeIR;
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

  @AutoLogOutput(key = "Roller/MickyMouseIsCurrentSpiked?")
  public boolean isCurrentSpike() {
    return inputs.feederSupplyCurrent > 25 && inputs.feederTorqueCurrent > 120 && Robot.isReal();
  }

  public Command setIntakeMode(boolean brake) {
    return this.run(() -> io.setIntakeMode(brake));
  }

  public Command defaultCommand() {
    return this.run(
            () -> {
              setIntakeVoltage(0);
              setFeederVoltage(0);
            })
        .withName("Default Command");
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
  public Command setVoltage(double voltageLower, double voltageUpper) {
    return this.run(
            () -> {
              setIntakeVoltage(voltageLower);
              setFeederVoltage(voltageUpper);
            })
        .withName("Set Voltage Command");
  }
}

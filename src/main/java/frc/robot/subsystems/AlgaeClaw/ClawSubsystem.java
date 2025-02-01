package frc.robot.subsystems.AlgaeClaw;

import static edu.wpi.first.units.Units.Second;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class ClawSubsystem extends SubsystemBase {
  private static final double launchSpeedRight = 1.0;
  private static final double launchSpeedLeft = 1.0;
  private static final double intakeSpeedRight = -1.0;
  private static final double intakeSpeedLeft = -0.2;
  // private static final double launchDelay = 1.0;

  private final ClawIO io;
  private final ClawIOInputsAutoLogged inputs = new ClawIOInputsAutoLogged();

  public ClawSubsystem(ClawIO io) {
    this.io = io;
    setDefaultCommand(
        run(
            () -> {
              setVoltages(0,0);
            }));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("AlgaeClaw", inputs);
  }

  public void setVoltages(double voltageLeft, double voltageRight) {
    io.setLeftVoltage(voltageLeft);
    io.setRightVoltage(voltageRight);
  }

  public Command setVoltageState(double voltageLeft, double voltageRight) {
    return this.run(() -> setVoltages(voltageLeft, voltageRight));
  }

  public void shootClampPiston() {
    io.setClampPistonState(Value.kForward);
  }

  public void resetClampPiston() {
    io.setClampPistonState(Value.kReverse);
  }

  public void shootLaunchPiston() {
    io.setClampPistonState(Value.kForward);
  }

  public void resetLaunchPiston() {
    io.setLaunchPistonState(Value.kReverse);
  }

  public Command runIntakeCommand() {
    return Commands.sequence(
            setVoltageState(intakeSpeedLeft, intakeSpeedRight)
                .withTimeout(Time.ofBaseUnits(0.1, Second)), // This never ends!
            AlgaeVisualizer.takeAlgae(),
            runOnce(
                () -> {
                  shootClampPiston();
                  // TODO: Just go through the IO and move piston logic to subsystem
                }))
        .withTimeout(Time.ofBaseUnits(0.3, Second))
        .finallyDo(() -> setVoltageState(0, 0));
  }

  public Command stopIntakeCommand() {
    return setVoltageState(0, 0);
  }

  /** Returns a command that intakes a algae. */
  public Command intakeCommand() {
    return new ConditionalCommand(
        stopIntakeCommand(), runIntakeCommand(), () -> AlgaeVisualizer.hasAlgae());
  }

  public Command runLauncherCommand(double gravity) {
    return Commands.sequence(
            setVoltageState(launchSpeedLeft, launchSpeedRight),
            runOnce(
                () -> {
                  resetClampPiston();
                  shootLaunchPiston();
                }),
            AlgaeVisualizer.shoot(gravity))
        .finallyDo(
            () -> {
              resetLaunchPiston();
              setVoltages(0, 0);
            });
  }

  public Command stopLauncherCommand() {
    return stopIntakeCommand();
  }

  /** Returns a command that launches a note. */
  public Command launchCommand(double gravity) {
    return new ConditionalCommand(
        runLauncherCommand(gravity), stopLauncherCommand(), () -> AlgaeVisualizer.hasAlgae());
  }

  public Command runLinearLauncherCommand() {
    return Commands.sequence(
            setVoltageState(launchSpeedLeft, launchSpeedRight),
            runOnce(
                () -> {
                  resetClampPiston();
                  shootLaunchPiston();
                }),
                AlgaeVisualizer.linearShoot())
        .finallyDo(
            () -> {
              resetLaunchPiston();
              setVoltages(0, 0);
            });
  }

  public Command stopLinearLauncherCommand() {
    return stopIntakeCommand();
  }

  /** Returns a command that launches a note. */
  public Command linearLaunchCommand() {
    return new ConditionalCommand(
        runLinearLauncherCommand(), stopLinearLauncherCommand(), () -> AlgaeVisualizer.hasAlgae());
  }
}

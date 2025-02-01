package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Arm;
import frc.robot.Constants.Claw;

import org.littletonrobotics.junction.Logger;

public class ClawSubsystem extends SubsystemBase {
  private static final double launchSpeedRight = 1.0;
  private static final double launchSpeedLeft = 1.0;
  private static final double intakeSpeedRight = -1.0;
  private static final double intakeSpeedLeft = -1.0;
  // private static final double launchDelay = 1.0;

  private final SimpleMotorFeedforward clawff;
  private final ProfiledPIDController clawController;

  private final ClawIO io;
  private final ClawIOInputsAutoLogged inputs = new ClawIOInputsAutoLogged();

  public ClawSubsystem(ClawIO io) {
    this.io = io;

    this.clawController = new ProfiledPIDController(Claw.kP, Arm.kI, Arm.kD, new Constraints(100, 100));
    this.clawff = new SimpleMotorFeedforward(Claw.kS, Claw.kV, Claw.kA);

    setDefaultCommand(
        run(
            () -> {
              setVoltages(0, 0);
            }));
  }


  public double calculateLinearVelocityMPS(double velocityRadPerSec){
    return velocityRadPerSec * Claw.WHEEL_RADIUS_METERS;
  }

  public double calculateEffort(double currentVelocity, double velocitySetpoint) {
    double clawEffort =
          this.clawController.calculate(currentVelocity, velocitySetpoint);

    double clawfeedforward =
          this.clawff.calculateWithVelocities(currentVelocity, velocitySetpoint);

    clawEffort += clawfeedforward;

    return clawEffort;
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

  public boolean atSetpointVelocity( double leftCurrentVelocity, double leftSetpoint, double rightCurrentVelocity, double rightSetpoint){
    if (rightCurrentVelocity == rightSetpoint && leftCurrentVelocity == leftSetpoint){
      return true;
    }
    else {
      return false;
    }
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
      setVoltageState(
        calculateEffort(calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec), intakeSpeedLeft),
        calculateEffort(calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec), intakeSpeedRight))
        .until(
          () -> atSetpointVelocity(calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec), intakeSpeedLeft, calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec), intakeSpeedRight)),
            AlgaeVisualizer.takeAlgae(),
            runOnce(
                () -> {
                  shootClampPiston();
                }))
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
            setVoltageState(
              calculateEffort(calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec), launchSpeedLeft),
              calculateEffort(calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec), launchSpeedRight))
              .until(
                () -> atSetpointVelocity(calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec), launchSpeedLeft, calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec), launchSpeedRight)),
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
            setVoltageState(
              calculateEffort(calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec), launchSpeedLeft),
              calculateEffort(calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec), launchSpeedRight))
              .until(
                () -> atSetpointVelocity(calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec), launchSpeedLeft, calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec), launchSpeedRight)),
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

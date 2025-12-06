package frc.robot.subsystems.Algae.AlgaeClaw;

import static edu.wpi.first.units.Units.Second;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class AlgaeClawSubsystem {
  public class ClawSubsystem extends SubsystemBase {
    private static final double launchSpeed = Constants.AlgaeConstants.AlgaeClaw.SHOOT_SPEED;
    private static final double intakeSpeed = -1.0;
    private static boolean SetpointReached = false;

    private SimpleMotorFeedforward clawff;
    private PIDController clawController;

    private final AlgaeClawIO io;
    private final AlgaeClawIOInputsAutoLogged inputs = new AlgaeClawIOInputsAutoLogged();

    private static final LoggedTunableNumber CLAW_KP_SIM =
        new LoggedTunableNumber("/clawKP", Constants.AlgaeConstants.AlgaeClaw.kP);
    private static final LoggedTunableNumber CLAW_KI_SIM =
        new LoggedTunableNumber("/clawKI", Constants.AlgaeConstants.AlgaeClaw.kI);
    private static final LoggedTunableNumber CLAW_KD_SIM =
        new LoggedTunableNumber("/clawKD", Constants.AlgaeConstants.AlgaeClaw.kD);
    private static final LoggedTunableNumber CLAW_KS_SIM =
        new LoggedTunableNumber("/clawKS", Constants.AlgaeConstants.AlgaeClaw.kS);
    private static final LoggedTunableNumber CLAW_KV_SIM =
        new LoggedTunableNumber("/clawKV", Constants.AlgaeConstants.AlgaeClaw.kV);
    private static final LoggedTunableNumber CLAW_KA_SIM =
        new LoggedTunableNumber("/clawKA", Constants.AlgaeConstants.AlgaeClaw.kA);

    public ClawSubsystem(AlgaeClawIO io) {
      this.io = io;

      this.clawController =
          new PIDController(CLAW_KP_SIM.get(), CLAW_KI_SIM.get(), CLAW_KD_SIM.get());

      this.clawff =
          new SimpleMotorFeedforward(CLAW_KS_SIM.get(), CLAW_KV_SIM.get(), CLAW_KA_SIM.get());
    }

    public double calculateLinearVelocityMPS(double velocityRadPerSec) {
      return velocityRadPerSec * Constants.AlgaeConstants.AlgaeClaw.WHEEL_RADIUS_METERS;
    }

    public double calculateEffort(double currentVelocity, double velocitySetpoint) {
      double clawEffort = this.clawController.calculate(currentVelocity, velocitySetpoint);
      double clawfeedforward =
          this.clawff.calculateWithVelocities(currentVelocity, velocitySetpoint);

      clawEffort += clawfeedforward;

      return clawEffort;
    }

    @Override
    public void periodic() {
      io.updateInputs(inputs);
      Logger.recordOutput(
          "Current VelocityMPS", calculateLinearVelocityMPS(inputs.velocityRadPerSec));
      Logger.processInputs("AlgaeClaw", inputs);
      Logger.recordOutput("Setpoint Reached", SetpointReached);
      Logger.recordOutput("MOI", Constants.AlgaeConstants.AlgaeClaw.CLAW_MOI);

      updateControllers();

      if (this.getCurrentCommand() != null)
        Logger.recordOutput("CurrentCommands/AlgaeClawCommand", this.getCurrentCommand().getName());
    }

    private void updateControllers() {
      LoggedTunableNumber.ifChanged(
          hashCode(),
          () -> clawController.setPID(CLAW_KP_SIM.get(), 0, CLAW_KD_SIM.get()),
          CLAW_KP_SIM,
          CLAW_KI_SIM,
          CLAW_KD_SIM);
      LoggedTunableNumber.ifChanged(
          hashCode(),
          () ->
              clawff =
                  new SimpleMotorFeedforward(
                      CLAW_KS_SIM.get(), CLAW_KV_SIM.get(), CLAW_KA_SIM.get()),
          CLAW_KS_SIM,
          CLAW_KV_SIM,
          CLAW_KA_SIM);
    }

    public void setVoltage(double voltage) {
      io.setVoltage(voltage);
    }

    public Command setVoltageState(Supplier<Double> voltage) {
      return this.run(() -> setVoltage(voltage.get()));
    }

    public boolean atSetpointVelocity(double currentVelocity, double setpoint) {
      if (EqualsUtil.epsilonEquals(currentVelocity, setpoint, 0.01)) {
        SetpointReached = true;
        return true;
      } else {
        return false;
      }
    }

    public Command stopMotorsCommand() {
      return new InstantCommand(
          () -> {
            SetpointReached = false;
            setVoltage(0);
          });
    }

    public Command simRunIntakeCommand() {
      return Commands.sequence(
              setVoltageState(() -> intakeSpeed).withTimeout(Time.ofBaseUnits(0.3, Second)),
              AlgaeClawVisualizer.takeAlgae())
          .andThen(stopMotorsCommand());
    }

    public Command runIntakeCommand() {
      return Commands.sequence(
              setVoltageState(() -> intakeSpeed).withTimeout(Time.ofBaseUnits(0.3, Second)),
              new RepeatCommand(new InstantCommand())
                  .until(() -> io.getBeamBreakState() == (false)))
          .andThen(stopMotorsCommand());
    }

    /** Returns a command that intakes a algae. */
    public Command simIntakeCommand() {
      return new ConditionalCommand(
          stopMotorsCommand(), simRunIntakeCommand(), () -> AlgaeClawVisualizer.hasAlgae());
    }

    public Command intakeCommand() {
      return new ConditionalCommand(
          stopMotorsCommand(), runIntakeCommand(), () -> !io.getBeamBreakState());
    }

    public Command simRunLauncherCommand(double gravity, double elevatorHeight) {
      return Commands.sequence(
          setVoltageState(
                  (Supplier<Double>)
                      (() ->
                          calculateEffort(
                              calculateLinearVelocityMPS(inputs.velocityRadPerSec), launchSpeed)))
              .until(
                  () ->
                      (boolean)
                          atSetpointVelocity(
                              calculateLinearVelocityMPS(inputs.velocityRadPerSec), launchSpeed)),
          AlgaeClawVisualizer.shoot(gravity, elevatorHeight),
          stopMotorsCommand());
    }

    public Command runLauncherCommand(double gravity) {
      return Commands.sequence(
          setVoltageState(
                  (Supplier<Double>)
                      (() ->
                          calculateEffort(
                              calculateLinearVelocityMPS(inputs.velocityRadPerSec), launchSpeed)))
              .until(
                  () ->
                      (boolean)
                          atSetpointVelocity(
                              calculateLinearVelocityMPS(inputs.velocityRadPerSec), launchSpeed)),
          new RepeatCommand(new InstantCommand()).until(() -> io.getBeamBreakState() == (true)),
          stopMotorsCommand());
    }

    /** Returns a command that launches a algae. */
    public Command simLaunchCommand(double gravity, double elevatorHeight) {
      return new ConditionalCommand(
          simRunLauncherCommand(gravity, elevatorHeight),
          stopMotorsCommand(),
          () -> AlgaeClawVisualizer.hasAlgae());
    }

    public Command launchCommand(double gravity) {
      return new ConditionalCommand(
          runLauncherCommand(gravity), stopMotorsCommand(), () -> io.getBeamBreakState());
    }

    public Command simRunLinearLauncherCommand(double elevatorHeight) {
      return Commands.sequence(
          setVoltageState(
                  (Supplier<Double>)
                      (() ->
                          calculateEffort(
                              calculateLinearVelocityMPS(inputs.velocityRadPerSec), launchSpeed)))
              .until(
                  () ->
                      (boolean)
                          atSetpointVelocity(
                              calculateLinearVelocityMPS(inputs.velocityRadPerSec), launchSpeed)),
          AlgaeClawVisualizer.linearShoot(elevatorHeight),
          stopMotorsCommand());
    }

    /** Returns a command that launches a algae. */
    public Command simLinearLaunchCommand(double elevatorHeight) {
      return new ConditionalCommand(
          simRunLinearLauncherCommand(elevatorHeight),
          stopMotorsCommand(),
          () -> AlgaeClawVisualizer.hasAlgae());
    }

    public Command simRunPreLoad() {
      return new InstantCommand(
          () -> {
            AlgaeClawVisualizer.setHasAlgae(true);
          });
    }

    public Command simPreLoad() {
      return new ConditionalCommand(
          stopMotorsCommand(), simRunPreLoad(), () -> AlgaeClawVisualizer.hasAlgae());
    }
  }
}

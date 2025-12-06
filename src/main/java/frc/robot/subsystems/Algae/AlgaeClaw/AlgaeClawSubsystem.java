package frc.robot.subsystems.Algae.AlgaeClaw;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Value;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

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
import frc.robot.subsystems.Algae.AlgaeClaw.AlgaeClawIO.AlgaeClawIOInputs;
import frc.robot.util.EqualsUtil;

public class AlgaeClawSubsystem {
    public class ClawSubsystem extends SubsystemBase {
      private static final double launchSpeed = Constants.AlgaeConstants.AlgaeClaw.SHOOT_SPEED;
      private static final double intakeSpeed = -1.0;    
      private static boolean SetpointReached = false;

      private final SimpleMotorFeedforward clawff;
      private final PIDController clawController;
    
      private final AlgaeClawIO io;
      private final AlgaeClawIOInputs inputs = new AlgaeClawIOInputs();
    
      public ClawSubsystem(AlgaeClawIO io) {
        this.io = io;
    
        this.clawController = new PIDController(Constants.AlgaeConstants.AlgaeClaw.kP, Constants.AlgaeConstants.AlgaeClaw.kI, Constants.AlgaeConstants.AlgaeClaw.kD);
        this.clawff = new SimpleMotorFeedforward(Constants.AlgaeConstants.AlgaeClaw.kS, Constants.AlgaeConstants.AlgaeClaw.kV, Constants.AlgaeConstants.AlgaeClaw.kA);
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
    
        if (this.getCurrentCommand() != null)
          Logger.recordOutput("CurrentCommands/AlgaeClawCommand", this.getCurrentCommand().getName());
      }
    
      public void setVoltage(double voltage) {
        io.setVoltage(voltage);
      }
    
      public Command setVoltageState(Supplier<Double> voltage) {
        return this.run(() -> setVoltage(voltage.get()));
      }
    
      public boolean atSetpointVelocity(
          double currentVelocity,
          double setpoint) {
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
                setVoltageState(() -> intakeSpeed)
                    .withTimeout(Time.ofBaseUnits(0.3, Second)),
                AlgaeClawVisualizer.takeAlgae())
            .andThen(stopMotorsCommand());
      }
    
      public Command runIntakeCommand() {
        return Commands.sequence(
                setVoltageState(() -> intakeSpeed)
                    .withTimeout(Time.ofBaseUnits(0.3, Second)),
                new RepeatCommand(new InstantCommand()).until(() -> io.getBeamBreakState() == (false))
        ).andThen(stopMotorsCommand());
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
                        () ->
                            calculateEffort(
                                calculateLinearVelocityMPS(inputs.velocityRadPerSec),
                                launchSpeed))
                    .until(
                        () ->
                            atSetpointVelocity(
                                calculateLinearVelocityMPS(inputs.velocityRadPerSec),
                                    launchSpeed)),
                AlgaeClawVisualizer.shoot(gravity, elevatorHeight),
                stopMotorsCommand()
        );
      }
    

      public Command runLauncherCommand(double gravity) {
        return Commands.sequence(
                setVoltageState(
                        () ->
                            calculateEffort(
                                calculateLinearVelocityMPS(inputs.velocityRadPerSec),
                                launchSpeed))
                    .until(
                        () ->
                            atSetpointVelocity(
                                calculateLinearVelocityMPS(inputs.velocityRadPerSec),
                                    launchSpeed)),
                new RepeatCommand(new InstantCommand()).until(() -> io.getBeamBreakState() == (true)),
                stopMotorsCommand()
                );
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
                        () ->
                            calculateEffort(
                                calculateLinearVelocityMPS(inputs.velocityRadPerSec),
                                launchSpeed))
                    .until(
                        () ->
                            atSetpointVelocity(
                                calculateLinearVelocityMPS(inputs.velocityRadPerSec),
                                    launchSpeed)),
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
              shootClampPiston();
              AlgaeVisualizer.setHasAlgae(true);
            });
      }
    
      public Command simPreLoad() {
        return new ConditionalCommand(
            stopMotorsCommand(), simRunPreLoad(), () -> AlgaeVisualizer.hasAlgae());
      }
    }    
}

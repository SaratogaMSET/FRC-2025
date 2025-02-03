package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.function.Consumer;
import java.util.function.DoublePredicate;
import org.littletonrobotics.junction.Logger;

// SteppableCommand (List of commands to run that run in order) but they are still bound in steps.

public class SteppableCommand extends Command {

  private final int totalSteps;

  private final Subsystem subsystem;

  private double currentStep;

  private Consumer<Double> setpointCommand;

  private DoublePredicate condition;

  private double maxHeight;

  public SteppableCommand(
      int totalSteps,
      Subsystem subsystem,
      Consumer<Double> setpointCommand,
      DoublePredicate condition,
      double maxHeight) {
    this.totalSteps = totalSteps;
    this.currentStep = 0.0;
    this.subsystem = subsystem;
    this.setpointCommand = setpointCommand;
    this.condition = condition;
    this.maxHeight = maxHeight;

    addRequirements(subsystem);
  }

  public void stepIncrement() {
    currentStep += maxHeight / totalSteps;
    if (currentStep > maxHeight) {
      currentStep = 0;
    }
    Logger.recordOutput("Step Value", currentStep);
  }

  @Override
  public void initialize() {
    // elevator.resetController();
    stepIncrement();
  }

  @Override
  public void execute() {
    setpointCommand.accept(currentStep); // .until(() -> elevator.atSetpoint(currentStep));
  }

  @Override
  public void end(boolean interrupted) {}

  @Override
  public boolean isFinished() {
    return (condition.test(currentStep));
  }
}

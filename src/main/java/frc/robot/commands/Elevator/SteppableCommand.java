package frc.robot.commands.Elevator;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator.Elevator;
import org.littletonrobotics.junction.Logger;

public class SteppableCommand extends Command {

  private final Elevator elevator;
  private final int totalSteps;

  private double currentStep;

  public SteppableCommand(Elevator elevatorSubsystem, int totalSteps) {
    this.elevator = elevatorSubsystem;
    this.totalSteps = totalSteps;
    this.currentStep = 1.0 / totalSteps;

    addRequirements(elevatorSubsystem);
  }

  public void stepIncrement() {
    currentStep += 1.0 / totalSteps;
    if (currentStep > 1) {
      currentStep = 0;
    }
    Logger.recordOutput("Step Value", currentStep);
  }

  @Override
  public void initialize() {
    // elevator.resetController();
  }

  @Override
  public void execute() {
    elevator.clampedPID(currentStep);
  }

  @Override
  public void end(boolean interrupted) {
    stepIncrement();
  }

  @Override
  public boolean isFinished() {
    // boolean is_at_step = ElevatorSubsystem.isAtSetpoint(currentStep);
    boolean is_at_step = elevator.atPosition(currentStep);
    Logger.recordOutput("Is at step", is_at_step);

    if (is_at_step) {
      return true;
    } else {
      return false;
    }
  }
}

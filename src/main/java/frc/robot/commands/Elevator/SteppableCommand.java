package frc.robot.commands.Elevator;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator.ElevatorSubsystem;

public class SteppableCommand extends Command {

  ElevatorSubsystem elevator;
  int step;

  public SteppableCommand(ElevatorSubsystem elevatorSubsystem, int step) {
    this.elevator = elevatorSubsystem;
    this.step = step;
    addRequirements(elevatorSubsystem);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    elevator.setSetpoint(step);
  }

  @Override
  public void end(boolean interrupted) {
    elevator.setVoltage(0.0, 0.0);
  }
}

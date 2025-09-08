package frc.robot.commands.SuperStructure;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator.Elevator;

public class HoldElevator extends Command {
  private final Elevator elevator;
  private double elevatorHeight;

  public HoldElevator(Elevator elevator) {
    this.elevator = elevator;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    elevatorHeight = elevator.getAverageExtension();
  }

  @Override
  public void execute() {
    elevator.clampedPID(elevatorHeight);
  }
}

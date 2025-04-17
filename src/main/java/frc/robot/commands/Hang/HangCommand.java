package frc.robot.commands.Hang;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Hang.Hang;

public class HangCommand extends Command {
  private Hang hang;
  public double radiansToTurn;
  public double targetRads;

  public HangCommand(Hang hang, double radiansToTurn) {
    this.hang = hang;
    this.radiansToTurn = radiansToTurn;
    addRequirements(hang);
  }

  @Override
  public void initialize() {
    hang.getAngleRads();
    targetRads = hang.getAngleRads() + radiansToTurn;
  }

  @Override
  public void execute() {
    if (hang.getAngleRads() < targetRads) {
      hang.setVoltage(Hang.HANG_VOLTAGE);
    } else {
      hang.setVoltage(Hang.HANG_HOLD_VOLTAGE);
    }
  }

  @Override
  public void end(boolean interrupted) {
    hang.setVoltage(0);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}

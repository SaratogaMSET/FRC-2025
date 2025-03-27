package frc.robot.commands.SuperStructure;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Coral.Arm.Arm;

public class HoldArm extends Command {
  private final Arm arm;
  private double armRads;

  public HoldArm(Arm arm) {
    this.arm = arm;
    addRequirements(arm);
  }

  @Override
  public void initialize() {
    armRads = arm.getPosRads();
  }

  @Override
  public void execute() {
    arm.clampedPID(armRads);
  }
}

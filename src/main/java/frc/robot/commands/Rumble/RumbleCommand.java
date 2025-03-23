package frc.robot.commands.Rumble;

import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
// TODO: Delete

public class RumbleCommand extends Command {
  private final double time;
  private final Timer timer = new Timer();
  private CommandXboxController controller;
  private CommandXboxController gunner;

  public RumbleCommand(
      double time, CommandXboxController controller, CommandXboxController gunner) {
    this.time = time;
    this.controller = controller;
    this.gunner = gunner;
    timer.start();
  }

  @Override
  public void initialize() {
    timer.reset();
    System.out.println(timer.get() + " RumbleCommand initialized");
  }

  @Override
  public void execute() {
    controller.setRumble(RumbleType.kLeftRumble, 1.0);
    controller.setRumble(RumbleType.kRightRumble, 1.0);
    gunner.setRumble(RumbleType.kLeftRumble, 1.0);
    gunner.setRumble(RumbleType.kRightRumble, 1.0);
  }

  @Override
  public void end(boolean interrupted) {
    controller.setRumble(RumbleType.kLeftRumble, 0.0);
    controller.setRumble(RumbleType.kRightRumble, 0.0);
    gunner.setRumble(RumbleType.kLeftRumble, 0.0);
    gunner.setRumble(RumbleType.kRightRumble, 0.0);
    System.out.println("RumbleCommand ended: " + interrupted);
  }

  @Override
  public boolean isFinished() {
    return timer.get() >= time;
  }
}

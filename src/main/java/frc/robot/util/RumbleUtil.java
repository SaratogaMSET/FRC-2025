package frc.robot.util;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class RumbleUtil {
  public Command rumbleCommand(CommandXboxController controller) {
    return Commands.startEnd(
        () -> {
          controller.setRumble(GenericHID.RumbleType.kLeftRumble, 1.0);
          controller.setRumble(GenericHID.RumbleType.kRightRumble, 1.0);
        },
        () -> {
          controller.setRumble(GenericHID.RumbleType.kLeftRumble, 0.0);
          controller.setRumble(GenericHID.RumbleType.kRightRumble, 0.0);
        });
  }
}

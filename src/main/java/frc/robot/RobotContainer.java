// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.AlgaeArm.ArmSubsystem;
import frc.robot.subsystems.AlgaeArm.ArmVizualizer;
import frc.robot.subsystems.AlgaeArm.HandIOSim;
import frc.robot.subsystems.AlgaeArm.LowerArmIOSim;
import frc.robot.subsystems.AlgaeArm.UpperArmIOSim;
import frc.robot.subsystems.AlgaeClaw.ClawIOSim;
import frc.robot.subsystems.AlgaeClaw.ClawSubsystem;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  public final ArmVizualizer sim;
  private final ArmSubsystem arm;
  private final ClawSubsystem claw;

  // Subsystems

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        arm = null;
        claw = null;
        break;

      case SIM:
        arm = new ArmSubsystem(new LowerArmIOSim(), new UpperArmIOSim(), new HandIOSim());
        claw = new ClawSubsystem(new ClawIOSim());
        break;

      default:
        arm = null;
        claw = null;

        break;
    }

    sim = new ArmVizualizer(arm);

    SmartDashboard.putData("Arm 0-90-45", (Sendable) this.arm.setArmPosition(0, 90, 45));
    SmartDashboard.putData("Arm 90-180-10", (Sendable) this.arm.setArmPosition(90, 180, 10));
    SmartDashboard.putData("Arm 135-45-45", (Sendable) this.arm.setArmPosition(135, 45, 45));
    SmartDashboard.putData("Algae Visualizer", (Sendable) claw.launchCommand());
    SmartDashboard.putData("Algae Intake", (Sendable) claw.intakeCommand());

    // Set up auto routines

    autoChooser = new LoggedDashboardChooser<>("Auto Choices", buildAutoChooser());

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    if (Constants.currentMode.equals(Constants.simMode)) {
      controller.y().onTrue(Commands.runOnce(() -> arm.setArmPosition(0, 90, 45)));
      controller.x().onTrue(Commands.runOnce(() -> arm.setArmPosition(90, 180, 10)));
      controller.a().onTrue(Commands.runOnce(() -> arm.setArmPosition(135, 45, 45)));
    }
  }

  public SendableChooser<Command> buildAutoChooser() {
    SendableChooser<Command> out = new SendableChooser<Command>();
    return out;
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}

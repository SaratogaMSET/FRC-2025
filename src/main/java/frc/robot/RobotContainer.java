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

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.CoralStrafeConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Arm.Arm;
import frc.robot.subsystems.Arm.ArmIOSim;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntakeIOSim;
import frc.robot.subsystems.Intake.Roller.Roller;
import frc.robot.subsystems.Intake.Roller.RollerIOSim;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);
  private final Arm arm;
  private final GroundIntake groundIntake;
  private final Roller roller;

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        arm = null;
        groundIntake = null;
        roller = null;
        drive =
            new Drive(
                Drive.createCamerasReal(),
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        // Real robot, instantiate hardware IO implementations
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        arm = new Arm(new ArmIOSim());
        groundIntake = new GroundIntake(new GroundIntakeIOSim());
        roller = new Roller(new RollerIOSim());
        drive =
            new Drive(
                Drive.createCamerasSim(),
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        break;

      default:
        // Replayed robot, disable IO implementations
        arm = null;
        groundIntake = null;
        roller = null;
        drive =
            new Drive(
                Drive.createVisionIOs(),
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }

    // Set up auto routines

    autoChooser = new LoggedDashboardChooser<>("Auto Choices", buildAutoChooser());

    SmartDashboard.putData(DriveCommands.joystickDrive(drive, () -> 0.2, () -> 0, () -> 0));

    SmartDashboard.putData(
        DriveCommands.autoAlignToPose(
                drive,
                () -> VisionConstants.TEST_POSE3D.toPose2d(),
                () -> new Translation2d(),
                false)
            .withName("AutoAlign"));

    SmartDashboard.putData(arm.setArmState(0, 0).withName("ArmZero"));
    SmartDashboard.putData(
        arm.setArmState(Units.degreesToRadians(60), Constants.CoralStrafeConstants.MAX_HEIGHT)
            .withName("ScoreRight"));
    SmartDashboard.putData(
        arm.setArmState(Units.degreesToRadians(60), CoralStrafeConstants.MIN_HEIGHT)
            .withName("ScoreLeft"));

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
    // arm.setDefaultCommand(arm.defaultCommand());
    // groundIntake.setDefaultCommand(
    //     groundIntake
    //         .setGroundIntakeState(Units.degreesToRadians(-90))
    //         .withName("Default Ground Intake Command"));
    // roller.setDefaultCommand(roller.defaultCommand());
    // controller.x().whileTrue(arm.armOneCommand());
    // controller.y().whileTrue(arm.threeDPrinterMaxCommand());
    // /*controller.a().whileTrue(arm.openClaw());
    // controller.b().whileTrue(arm.closeClaw());*/
    // SmartDashboard.putData("Ground Intake Down", this.groundIntake.setGroundIntakeState(0));
    // controller
    //     .y()
    //     .whileTrue(groundIntake.setGroundIntakeState(0).withName("Down Ground Intake Command"));
    // controller
    //     .x()
    //     .whileTrue(
    //         groundIntake
    //             .setGroundIntakeState(Units.degreesToRadians(90))
    //             .withName("Up Ground Intake Command"));
    // controller.x().whileTrue(roller.setVoltage(1));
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

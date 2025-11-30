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

import choreo.auto.AutoChooser;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.Autos.AutoPathHelper;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;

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
  public final CommandXboxController controller = new CommandXboxController(0);
  public final CommandXboxController gunner = new CommandXboxController(1);

  // Dashboard inputs
  private final AutoChooser autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    switch (Constants.currentMode) {
      case REAL:
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        // Real robot, instantiate hardware IO implementations
        break;

      case SIM:
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));

        break;

      default:
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }

    System.out.println("Superstructure Init");
    // Set up auto routines
    AutoPathHelper.createFactory(drive);
    autoChooser = buildAutoChooser();
    SmartDashboard.putData("AutoChooser", autoChooser);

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
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Gunner drives robot relative
    gunner
        .axisGreaterThan(1, 0.1)
        .or(gunner.axisLessThan(1, -0.1))
        .or(gunner.axisGreaterThan(0, 0.1))
        .or(gunner.axisLessThan(0, -0.1))
        .whileTrue(
            DriveCommands.robotRelativeDrive(
                drive, () -> -gunner.getLeftY() / 3, () -> -gunner.getLeftX() / 2, () -> 0));

    // Reset gyro to 0° when Y button is pressed
    controller
        .y()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), new Rotation2d())),
                    drive)
                .ignoringDisable(true));
  }

  public AutoChooser buildAutoChooser() {

    AutoChooser out = new AutoChooser();
    out.addRoutine(
        "Madtown Pookie2",
        () ->
            AutoPathHelper.choreo_repulsorRoutine(
                drive, "Mihir_Path1", "Mihir_Path3", "Mihir_Path5", "Mihir_Path7"));

    out.addRoutine(
        "Madtown Pookie3",
        () ->
            AutoPathHelper.choreo_repulsorRoutine(
                drive,
                "LEFT_START to I",
                "Mihir_Path3",
                "CORAL_STATION_LEFT to A",
                "CORAL_STATION_RIGHT to C",
                "RIGHT_START to E",
                "Mihir_Path1",
                "Mihir_Path5",
                "Mihir_Path7"));

    return out;
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.selectedCommand();
  }

  private void rumbleOn() {
    controller.setRumble(RumbleType.kLeftRumble, 1.0);
    controller.setRumble(RumbleType.kRightRumble, 1.0);
    gunner.setRumble(RumbleType.kLeftRumble, 1.0);
    gunner.setRumble(RumbleType.kRightRumble, 1.0);
  }

  private void rumbleOff() {
    controller.setRumble(RumbleType.kLeftRumble, 0.0);
    controller.setRumble(RumbleType.kRightRumble, 0.0);
    gunner.setRumble(RumbleType.kLeftRumble, 0.0);
    gunner.setRumble(RumbleType.kRightRumble, 0.0);
  }

  public Command rumbleCommandStartEnd() {
    return Commands.startEnd(this::rumbleOn, this::rumbleOff);
  }

  public Command rumbleCommandStart() {
    return Commands.runOnce(this::rumbleOn);
  }

  public Command rumbleCommandEnd() {
    return Commands.runOnce(this::rumbleOff);
  }
}

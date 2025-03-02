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

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.AlgaePivot;
import frc.robot.Constants.VisionConstants;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.AlgaeClaw.AlgaeVisualizer;
import frc.robot.subsystems.AlgaeClaw.ClawIOSim;
import frc.robot.subsystems.AlgaeClaw.ClawSubsystem;
import frc.robot.subsystems.AlgaePivot.AlgaePivotSimIO;
import frc.robot.subsystems.AlgaePivot.AlgaePivotSubsystem;
import frc.robot.subsystems.AlgaePivot.AlgaePivotVizualizer;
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
  public final AlgaePivotVizualizer sim;
  private final AlgaePivotSubsystem algaePivot;
  private final ClawSubsystem claw;
  private final Drive drive;

  // Subsystems

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
        // TODO: add actual stuff for real
      case REAL:
        algaePivot = null;
        claw = null;
        drive =
            new Drive(
                Drive.createCamerasReal(),
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        break;

      case SIM:
        algaePivot = new AlgaePivotSubsystem(new AlgaePivotSimIO());
        claw = new ClawSubsystem(new ClawIOSim());
        drive =
            new Drive(
                Drive.createCamerasSim(),
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        AlgaeVisualizer.setRobotPoseSupplier(() -> drive.getPose());
        break;

      default:
        algaePivot = null;
        claw = null;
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

    sim = new AlgaePivotVizualizer(algaePivot);
    algaePivot.setDefaultCommand(algaePivot.holdArmPosition());

    SmartDashboard.putData(
        "Pre-Load",
        Commands.sequence(
                algaePivot.setArmPosition(AlgaePivot.INTAKE_ANGLE_DEGREES), claw.simPreLoad())
            .withName("Pre-Load"));
    SmartDashboard.putData("Arm 0", algaePivot.setArmPosition(0).withName("Arm 0"));
    SmartDashboard.putData("Arm 90", algaePivot.setArmPosition(90).withName("Arm 90"));
    SmartDashboard.putData("Arm 180", algaePivot.setArmPosition(180).withName("Arm 180"));
    SmartDashboard.putData("Arm 135", algaePivot.setArmPosition(135).withName("Arm 135"));
    SmartDashboard.putData(
        "Algae Linear Launcher",
        Commands.sequence(
                algaePivot.setArmPosition(AlgaePivot.DEFAULT_LAUNCH_ANGLE_DEGREES),
                claw.simLinearLaunchCommand(0))
            .withName("Sim Algae Linear Launcher"));
    SmartDashboard.putData(
        "Algae Launcher",
        Commands.sequence(
                algaePivot.setArmPosition(AlgaeVisualizer.calculateLauncherAngle()),
                claw.simLaunchCommand(Constants.Gravity.SARATOGA, 0))
            .withName("Sim Algae Launcher"));
    SmartDashboard.putData(
        "Algae Intake",
        Commands.sequence(
                algaePivot.setArmPosition(AlgaePivot.INTAKE_ANGLE_DEGREES), claw.simIntakeCommand())
            .withName(" Algae Intake"));
    SmartDashboard.putData(
        "Reset Algae",
        Commands.runOnce(() -> AlgaeVisualizer.resetAlgae()).withName("Sim Reset Algae"));
    SmartDashboard.putData(
        "Clear Algae",
        Commands.runOnce(() -> AlgaeVisualizer.clearAlgae()).withName("Sim Clear Algae"));
    SmartDashboard.putData(
        "Add Algae", Commands.runOnce(() -> AlgaeVisualizer.addAlgae()).withName("Sim Add Algae"));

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
    // algaePivot.setDefaultCommand(
    //     new InstantCommand( () -> ClawSubsystem.stopMotorsCommand()));
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Lock to 0° when A button is held
    controller
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> new Rotation2d()));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Reset gyro to 0° when B button is pressed
    controller
        .b()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), new Rotation2d())),
                    drive)
                .ignoringDisable(true));

    if (Constants.currentMode.equals(Constants.simMode)) {
      controller.y().onTrue(Commands.runOnce(() -> algaePivot.setArmPosition(90)));
      controller.x().onTrue(Commands.runOnce(() -> algaePivot.setArmPosition(180)));
      controller.a().onTrue(Commands.runOnce(() -> algaePivot.setArmPosition(135)));
    }
  }

  public SendableChooser<Command> buildAutoChooser() {
    SendableChooser<Command> out = new SendableChooser<Command>();

    // Set up SysId routines
    out.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    out.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    out.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    out.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    out.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    out.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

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

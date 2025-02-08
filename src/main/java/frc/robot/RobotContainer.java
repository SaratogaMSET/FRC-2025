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
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.VisionConstants;
import frc.robot.commands.Autos.AutoPathHelper;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.Elevator.SteppableCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Arm.Arm;
import frc.robot.subsystems.Arm.ArmIO;
import frc.robot.subsystems.Arm.ArmIOSim;
import frc.robot.subsystems.Elevator.ElevatorIO;
import frc.robot.subsystems.Elevator.ElevatorIOReal;
import frc.robot.subsystems.Elevator.ElevatorIOSim;
import frc.robot.subsystems.Elevator.ElevatorSubsystem;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntakeIO;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntakeIOSim;
import frc.robot.subsystems.Intake.Roller.Roller;
import frc.robot.subsystems.Intake.Roller.RollerIO;
import frc.robot.subsystems.Intake.Roller.RollerIOSim;
import frc.robot.subsystems.SuperstructureVisualizer;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.util.RepulsorFieldPlanner;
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
  private final CommandXboxController gunner = new CommandXboxController(1);

  private Arm arm;
  private GroundIntake groundIntake;
  private Roller roller;

  private ElevatorSubsystem elevator =
      new ElevatorSubsystem(
          Constants.currentMode == Constants.Mode.REAL
              ? new ElevatorIOReal()
              : new ElevatorIOSim());

  private final SuperstructureVisualizer superstructureVisualizer;

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  private final RepulsorFieldPlanner obstacles = new RepulsorFieldPlanner();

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

    if (arm == null) arm = new Arm(new ArmIO() {});
    if (elevator == null) elevator = new ElevatorSubsystem(new ElevatorIO() {});
    if (roller == null) roller = new Roller(new RollerIO() {});
    if (groundIntake == null) groundIntake = new GroundIntake(new GroundIntakeIO() {});

    // Set up auto routines
    AutoPathHelper.createFactory(drive);
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", buildAutoChooser());

    superstructureVisualizer = new SuperstructureVisualizer("SuperStructure", null);

    SmartDashboard.putData(
        DriveCommands.autoAlignToPose(
                drive,
                () -> VisionConstants.TEST_POSE3D.toPose2d(),
                () -> new Translation2d(),
                false)
            .withName("AutoAlign"));

    SmartDashboard.putData(
        DriveCommands.alignToFieldPose(drive, VisionConstants.TEST_POSE3D.toPose2d())
            .withName("AutoAlign -> AKIT DEFAULT"));

    SmartDashboard.putData(
        arm.setArmState(Units.degreesToRadians(60), Constants.CoralStrafeConstants.MAX_HEIGHT)
            .withName("Score Right"));

    SmartDashboard.putData(groundIntake.setGroundIntakeState(0).withName("Ground Intake Down"));

    SmartDashboard.putData(elevator.setElevatorState(1).withName("Elevator Up"));

    SmartDashboard.putData(elevator.setElevatorState(0).withName("Elevator Down"));

    SmartDashboard.putData(
        arm.setArmState(Units.degreesToRadians(120), Constants.CoralStrafeConstants.MAX_HEIGHT)
            .alongWith(elevator.setElevatorState(1))
            .withName("Score L4"));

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
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    elevator.setDefaultCommand(
        elevator.setElevatorState(0)
        // elevator
        //     .setVoltageState(ElevatorConstants.Sim.kG, ElevatorConstants.Sim.kG)
        //     .withName("Elevator Default Command")
        );

    // Lock to 0° when A button is held
    // controller
    //     .a()
    //     .whileTrue(
    //         DriveCommands.joystickDriveAtAngle(
    //             drive,
    //             () -> -controller.getLeftY(),
    //             () -> -controller.getLeftX(),
    //             () -> new Rotation2d()));
    controller
        .a()
        .whileTrue(
            DriveCommands.autoAlignToPose(
                    drive,
                    () -> VisionConstants.TEST_POSE3D.toPose2d(),
                    () -> new Translation2d(),
                    false)
                .withName("AutoAlign"));
    // DriveCommands.alignToFieldPoseWithObstacles(
    //     drive, new Pose2d(2.5, 1.5, Rotation2d.fromDegrees(90)) // Target pose
    //     ));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    gunner.b().onTrue(new SteppableCommand(elevator, 3));

    gunner.y().whileTrue(elevator.setElevatorState(1).withName("Elevator Position Command"));

    gunner.a().whileTrue(elevator.setElevatorState(0).withName("Elevator Position Command"));

    // Align to a specific field pose when Y button is pressed
    controller
        .y()
        .onTrue(
            DriveCommands.alignToFieldPose(
                drive, new Pose2d(2.5, 1.5, Rotation2d.fromDegrees(90)) // Target pose
                ));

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

    arm.setDefaultCommand(
        arm.setArmState(Constants.CoralArmConstants.MIN_ANGLE, 0).withName("Arm Default"));

    groundIntake.setDefaultCommand(
        groundIntake
            .setGroundIntakeState(Units.degreesToRadians(90)) // Idle position
            .withName("Ground Intake Default"));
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
    out.addOption("Basic Auto", AutoPathHelper.choreoCommand(drive, "Right 1 Coral"));
    out.addOption("Basic Path Merger", AutoPathHelper.BasicAuto(drive, "Right Coral", 2));

    out.addOption("Elevator SysId (Quasistatic Forward)", elevator.sysIdQuasistaticFront());
    out.addOption("Elevator SysId (Quasistatic Reverse)", elevator.sysIdQuasistaticReverse());
    out.addOption("Elevator SysId (Dynamic Forward)", elevator.sysIdDynamicFront());
    out.addOption("Elevator SysId (Dynamic Reverse)", elevator.sysIdDynamicReverse());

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

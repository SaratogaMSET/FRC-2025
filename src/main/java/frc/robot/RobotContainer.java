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
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.commands.Autos.AutoPathHelper;
import frc.robot.commands.Coral.CoralCommands;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.SuperStructure.FollowCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Coral.Arm.Arm;
import frc.robot.subsystems.Coral.Arm.ArmIOReal;
import frc.robot.subsystems.Coral.Arm.ArmIOSim;
import frc.robot.subsystems.Coral.CoralVisualizer;
import frc.robot.subsystems.Coral.Strafe.Strafe;
import frc.robot.subsystems.Coral.Strafe.StrafeIOReal;
import frc.robot.subsystems.Coral.Strafe.StrafeIOSim;
import frc.robot.subsystems.Elevator.Elevator;
import frc.robot.subsystems.Elevator.ElevatorIOReal;
import frc.robot.subsystems.Elevator.ElevatorIOSim;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntakeIOReal;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntakeIOSim;
import frc.robot.subsystems.Intake.Roller.Roller;
import frc.robot.subsystems.Intake.Roller.RollerIOReal;
import frc.robot.subsystems.Intake.Roller.RollerIOSim;
import frc.robot.subsystems.SuperstructureVisualizer;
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

  public final Arm arm;
  public final Strafe strafe;
  public final GroundIntake groundIntake;
  public final Roller roller;
  public final Elevator elevator;

  private final SuperstructureVisualizer superstructureVisualizer;

  // Dashboard inputs
  private final AutoChooser autoChooser;
  public final SuperStructure superstructure;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        arm = new Arm(new ArmIOReal());
        strafe = new Strafe(new StrafeIOReal());
        groundIntake = new GroundIntake(new GroundIntakeIOReal());
        roller = new Roller(new RollerIOReal());
        elevator = new Elevator(new ElevatorIOReal());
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
        strafe = new Strafe(new StrafeIOSim());
        groundIntake = new GroundIntake(new GroundIntakeIOSim());
        roller = new Roller(new RollerIOSim());
        elevator = new Elevator(new ElevatorIOSim());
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
        strafe = null;
        groundIntake = null;
        roller = null;
        elevator = null;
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

    CoralVisualizer.setRobotPoseSupplier(() -> drive.getPose());
    CoralVisualizer.setArmAngleSupplier(() -> new Rotation2d(arm.getPosRads()));
    CoralVisualizer.setStrafePositionSupplier(() -> strafe.getPosMeters());
    CoralVisualizer.setElevatorHeightSupplier(() -> elevator.getAverageExtension());

    System.out.println("Superstructure Init");
    // Set up auto routines
    superstructure = new SuperStructure(this);
    AutoPathHelper.createFactory(drive, superstructure);
    autoChooser = buildAutoChooser();
    SmartDashboard.putData("AutoChooser", autoChooser);
    superstructureVisualizer = new SuperstructureVisualizer("SuperStructure", null);

    SmartDashboard.putData(elevator.runServo().withName("Servo"));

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
        CoralCommands.setArmAndStrafeStateAvoidingCollision(
                strafe, arm, Units.degreesToRadians(60), CoralStrafeConstants.MAX_HEIGHT)
            // setArmStateAvoidingCollision(Units.degreesToRadians(60),
            // CoralStrafeConstants.MAX_HEIGHT)
            .withName("Score Right"));

    SmartDashboard.putData(groundIntake.setGroundIntakeState(0).withName("Ground Intake Down"));

    SmartDashboard.putData(
        elevator.setElevatorState(ElevatorConstants.SOFT_LIMIT_HEIGHT).withName("Elevator Up"));

    SmartDashboard.putData(elevator.setElevatorState(0).withName("Elevator Down"));

    SmartDashboard.putData(
        arm.setStateNaive(Units.degreesToRadians(120))
            .alongWith(strafe.setStateNaive(CoralStrafeConstants.MAX_HEIGHT / 2))
            .alongWith(elevator.setElevatorState(0.62))
            .withName("Score L4 Naive"));

    SmartDashboard.putData(
        CoralCommands.setArmAndStrafeStateAvoidingCollision(
                strafe, arm, Units.degreesToRadians(120), CoralStrafeConstants.MAX_HEIGHT)
            // setArmStateAvoidingCollision(Units.degreesToRadians(120),
            // CoralStrafeConstants.MAX_HEIGHT)
            .alongWith(elevator.setElevatorState(0.3))
            .withName("Score L4"));

    // SmartDashboard.putData(
    //     arm.setArmStateAvoidingCollision(
    //             Units.degreesToRadians(-45), CoralStrafeConstants.MIN_HEIGHT)
    //         .alongWith(elevator.setElevatorState(0))
    //         .withName("Test"));

    SmartDashboard.putData(
        new FollowCommand(
            arm,
            strafe,
            elevator,
            RobotState.coralScorePoses(
                RobotState.coralForwardKinematics(
                        CoralStrafeConstants.MAX_HEIGHT, 0.3, Units.degreesToRadians(90))
                    .getTranslation(),
                RobotState.coralForwardKinematics(
                        CoralStrafeConstants.MAX_HEIGHT, 0.3, Units.degreesToRadians(90))
                    .getTranslation()
                    .plus(new Translation3d(0, 0.2, -0.2))
                // RobotState.coralForwardKinematics(
                //         CoralStrafeConstants.MAX_HEIGHT, 0.635, Units.degreesToRadians(135))
                //     .getTranslation()
                )));

    SmartDashboard.putData(
        new FollowCommand(
                arm,
                strafe,
                elevator,
                RobotState.coralScorePoses(
                    RobotState.coralForwardKinematics(
                            CoralStrafeConstants.MIN_HEIGHT, 0, Units.degreesToRadians(-45))
                        .getTranslation(),
                    RobotState.coralForwardKinematics(
                            CoralStrafeConstants.MIN_HEIGHT, 0.3, Units.degreesToRadians(30))
                        .getTranslation()
                        .plus(new Translation3d(0, 0.2, -0.2))
                    // RobotState.coralForwardKinematics(
                    //         CoralStrafeConstants.MAX_HEIGHT, 0.635, Units.degreesToRadians(135))
                    //     .getTranslation()
                    ))
            .withName("Test2"));

    SmartDashboard.putData(strafe.alignWithReef());

    SmartDashboard.putData(
        roller
            .setVoltage(12)
            .alongWith(Commands.run(() -> CoralVisualizer.takeAutoCoral()))
            .alongWith(groundIntake.setGroundIntakeState(0))
            .withName("Run Intake"));

    SmartDashboard.putData(
        Commands.runOnce(() -> elevator.resetEncoders(), elevator)
            .withName("Reset Elevator")
            .ignoringDisable(true));

    SmartDashboard.putData(
        Commands.runOnce(() -> strafe.resetEncoder(), arm)
            .withName("Reset Strafe")
            .ignoringDisable(true));

    SmartDashboard.putData(
        Commands.runOnce(() -> elevator.setBrakeMode(false), elevator)
            .withName("Elevator Coast")
            .ignoringDisable(true));

    SmartDashboard.putData(strafe.home().withName("Home Arm"));

    SmartDashboard.putData(elevator.elevatorHomeCommand().withName("Home Elevator"));

    // Configure the button bindings
    configureButtonBindings();

    // Testing only
    arm.setBrakeMode(false);
    strafe.setBrakeMode(false);
    elevator.setBrakeMode(false);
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

    groundIntake.setDefaultCommand(
        groundIntake
            .setGroundIntakeState(Units.degreesToRadians(90)) // Idle position
            .withName("Ground Intake Default"));

    elevator.setDefaultCommand(elevator.setElevatorState(0.0));

    roller.setDefaultCommand(roller.setVoltage(0));

    arm.setDefaultCommand(arm.setStateNaive(Units.degreesToRadians(90)).withName("Arm Default"));

    strafe.setDefaultCommand(strafe.setStateNaive(0));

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

    // Align to a specific field pose when Y button is pressed
    controller
        .y()
        .onTrue(
            DriveCommands.alignToFieldPose(
                drive, new Pose2d(2.5, 1.5, Rotation2d.fromDegrees(90)) // Target
                // pose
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
  }

  public AutoChooser buildAutoChooser() {
    AutoChooser out = new AutoChooser();

    // Set up SysId routines
    out.addCmd(
        "Drive Wheel Radius Characterization",
        () -> DriveCommands.wheelRadiusCharacterization(drive));
    out.addCmd(
        "Drive Simple FF Characterization", () -> DriveCommands.feedforwardCharacterization(drive));
    out.addCmd(
        "Drive SysId (Quasistatic Forward)",
        () -> drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    out.addCmd(
        "Drive SysId (Quasistatic Reverse)",
        () -> drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    out.addCmd(
        "Drive SysId (Dynamic Forward)", () -> drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    out.addCmd(
        "Drive SysId (Dynamic Reverse)", () -> drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));
    out.addCmd("Basic Auto", () -> AutoPathHelper.choreoCommand(drive, "Right 1 Coral"));
    out.addRoutine(
        "Basic Path Merger", () -> AutoPathHelper.BasicAutoTriggers(drive, "Right Coral", 2));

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

  //   public Command setArmStateAvoidingCollision(double armAngle, double strafeDistance) {
  //     return strafe
  //         .setStateNaive(0) // Laterator zero
  //         .until(() -> strafe.atPosition(0)) // Bring in(laterator zero)
  //         .andThen(arm.setStateNaive(armAngle)) // Arm to Goal
  //         .until(() -> arm.atPosition(armAngle)) // Arm at Goal
  //         .andThen(arm.setStateNaive(armAngle))
  //         .alongWith(strafe.setStateNaive(strafeDistance)) // Move Latertor to goal. Runs
  // indefinetly
  //         .withName("Collision Check Arm Set State");
  //   }
}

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
import frc.robot.SuperStructure.SuperStructureState;
import frc.robot.commands.Autos.AutoPathHelper;
import frc.robot.commands.Coral.CoralCommands;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.GroundIntake.GroundIntakeDeploy;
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
import frc.robot.subsystems.Vision.Vision;
import frc.robot.subsystems.Vision.VisionConstants;
import frc.robot.subsystems.Vision.VisionIOLimelight;
import frc.robot.subsystems.Vision.VisionIOPhotonVisionSim;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.util.RepulsorFieldPlanner;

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
  public final Vision vision;

  // Dashboard inputs
  private final AutoChooser autoChooser;
  public final SuperStructure superstructure;

  private final RepulsorFieldPlanner obstacles = new RepulsorFieldPlanner();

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
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        // Real robot, instantiate hardware IO implementations
        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOLimelight(
                    VisionConstants.camera0Name,
                    VisionConstants.robotToCamera0,
                    drive::getRotation),
                new VisionIOLimelight(
                    VisionConstants.camera1Name,
                    VisionConstants.robotToCamera1,
                    drive::getRotation));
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
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVisionSim(
                    VisionConstants.camera0Name,
                    VisionConstants.robotToCamera0,
                    drive::getBlindPose),
                new VisionIOPhotonVisionSim(
                    VisionConstants.camera1Name,
                    VisionConstants.robotToCamera1,
                    drive::getBlindPose));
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
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        vision = null;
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

    // Rumble Controller
    // Command rumbleCommand = RumbleUtil.rumbleCommand(controller);
    // SmartDashboard.putData("RumbleController", rumbleCommand);

    SmartDashboard.putData(elevator.runServo().withName("Servo"));

    SmartDashboard.putData(elevator.runTestCurrent().withName("Test TorqueFOC Elevator"));

    SmartDashboard.putData(elevator.runTestPosition().withName("Arbitary Sepoint"));

    SmartDashboard.putData(
        DriveCommands.joystickDrive(drive, () -> 0.5, () -> 0, () -> 0)
            .withName("Drivetrain Forward"));

    SmartDashboard.putData(
        DriveCommands.autoAlignToPose(
                drive,
                () -> frc.robot.subsystems.Vision.VisionConstants.TEST_POSE3D.toPose2d(),
                () -> new Translation2d(),
                false)
            .withName("AutoAlign"));

    SmartDashboard.putData(
        DriveCommands.alignToFieldPose(
                drive, frc.robot.subsystems.Vision.VisionConstants.TEST_POSE3D.toPose2d())
            .withName("AutoAlign -> AKIT DEFAULT"));

    SmartDashboard.putData(
        CoralCommands.setArmAndStrafeStateAvoidingCollision(
                strafe, arm, Units.degreesToRadians(60), CoralStrafeConstants.MAX_HEIGHT)
            .withName("Score Right"));

    SmartDashboard.putData(groundIntake.setGroundIntakeState(0).withName("Ground Intake Down"));

    SmartDashboard.putData(
        elevator
            .setElevatorState(() -> ElevatorConstants.SOFT_LIMIT_HEIGHT)
            .withName("Elevator Up"));

    SmartDashboard.putData(elevator.setElevatorState(() -> 0.0).withName("Elevator Down"));

    SmartDashboard.putData(
        arm.setStateNaive(() -> Units.degreesToRadians(120))
            .alongWith(strafe.setStateNaive(() -> CoralStrafeConstants.MAX_HEIGHT / 2))
            .alongWith(elevator.setElevatorState(() -> 0.62))
            .withName("Score L4 Naive"));

    SmartDashboard.putData(
        CoralCommands.setArmAndStrafeStateAvoidingCollision(
                strafe, arm, Units.degreesToRadians(120), CoralStrafeConstants.MAX_HEIGHT)
            .alongWith(elevator.setElevatorState(() -> 0.3))
            .withName("Score L4"));

    SmartDashboard.putData(
        CoralCommands.setArmAndStrafeStateAvoidingCollision(
                strafe, arm, Units.degreesToRadians(80), 0)
            .alongWith(elevator.setElevatorState(() -> 0.2))
            .withName("Prep Horizontal Score"));

    SmartDashboard.putData(
        new FollowCommand(
                arm,
                elevator,
                RobotState.coralScorePoses(
                    Units.degreesToRadians(80), 0.2, Units.degreesToRadians(100), 0.2))
            .withName("Follow Command Horizontal"));

    SmartDashboard.putData(
        new FollowCommand(
                arm,
                elevator,
                RobotState.coralScorePoses(
                    Units.degreesToRadians(80), 0.2, Units.degreesToRadians(80), 0.5))
            .withName("Follow Command Vertical"));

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

    SmartDashboard.putData(CoralCommands.homeStrafe(arm, strafe).withName("Home Arm"));

    SmartDashboard.putData(elevator.elevatorHomeCommand().withName("Home Elevator"));

    SmartDashboard.putData(
        superstructure
            .setStateCommand(SuperStructureState.DIAGNOSTIC_STATE).ignoringDisable(true)
            .withName("Diagnostic/Diagnostic Mode"));
    SmartDashboard.putData(
        superstructure.setStateCommand(SuperStructureState.IDLE).ignoringDisable(true).withName("Diagnostic/Diagnostic Exit"));

    // Configure the button bindings
    setUpDiagnosticCommands();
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

    gunner
        .axisGreaterThan(1, 0.1)
        .or(gunner.axisLessThan(1, -0.1))
        .whileTrue(
            DriveCommands.robotRelativeDrive(
                drive, () -> -gunner.getLeftY() / 3, () -> 0, () -> 0));

    groundIntake.setDefaultCommand(groundIntake.setVoltageState(0));

    // groundIntake
    //     .setGroundIntakeState(Units.degreesToRadians(90)) // Idle position
    //     .withName("Ground Intake Default"));

    // elevator.setDefaultCommand(
    //     elevator.setElevatorState(() -> Elevator.IDLE).withName("Elevator Default"));

    roller.setDefaultCommand(roller.setVoltage(0));

    /* Positive votlage deploys downwards(inverts inside command) */
    gunner.povUp().whileTrue(new GroundIntakeDeploy(groundIntake, 1, 4, 1.5));

    // arm.setDefaultCommand(
    //     CoralCommands.setArmAndStrafeStateAvoidingCollision(strafe, arm, CoralPositions.IDLE)
    //         .withName("Arm Default"));

    arm.setDefaultCommand(arm.holdPosition());
    elevator.setDefaultCommand(elevator.holdPosition());
    strafe.setDefaultCommand(strafe.holdCommand());

    // Lock to 0° when A button is held
    // controller
    //     .rightBumper()
    //     .whileTrue(
    //         DriveCommands.joystickDriveAtAngle(
    //             drive,
    //             () -> -controller.getLeftY(),
    //             () -> -controller.getLeftX(),
    //             () -> drive.getNearestReefRotation()));

    // controller
    //     .a()
    //     .whileTrue(
    //         DriveCommands.autoAlignToPose(
    //                 drive,
    //                 () -> VisionConstants.TEST_POSE3D.toPose2d(),
    //                 () -> new Translation2d(),
    //                 false)
    //             .withName("AutoAlign"));

    // DriveCommands.alignToFieldPoseWithObstacles(
    //     drive, new Pose2d(2.5, 1.5, Rotation2d.fromDegrees(90)) // Target pose
    //     ));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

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
    // controller.leftBumper().whileTrue(DriveCommands.goToBranchWithObstacles(drive, () -> true));
    // controller.rightBumper().whileTrue(DriveCommands.goToBranchWithObstacles(drive, () ->
    // false));
  }

  public void setUpDiagnosticCommands() {
    SmartDashboard.putData(
        "Diagnostic/DT/Drivetrain Forward",
        DriveCommands.joystickDrive(drive, () -> 0.5, () -> 0, () -> 0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/DT/Drivetrain Backward",
        DriveCommands.joystickDrive(drive, () -> -0.5, () -> 0, () -> 0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/DT/Drivetrain Left",
        DriveCommands.joystickDrive(drive, () -> 0, () -> -0.5, () -> 0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/DT/Drivetrain Right",
        DriveCommands.joystickDrive(drive, () -> 0, () -> 0.5, () -> 0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/DT/Drivetrain Clockwise",
        DriveCommands.joystickDrive(drive, () -> 0, () -> 0, () -> 0.5).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/DT/Drivetrain CounterClockwise",
        DriveCommands.joystickDrive(drive, () -> -0.5, () -> 0, () -> -0.5).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/DT/Reset Gyro",
        Commands.runOnce(
            () -> drive.setPose(new Pose2d(drive.getPose().getTranslation(), new Rotation2d())),
            drive));

    SmartDashboard.putData(
        "Diagnostic/Roller/Run Both Rollers 8V",
        roller
            .setVoltage(8)
            .alongWith(Commands.run(() -> CoralVisualizer.takeAutoCoral()))
            .ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Roller/Run Feeder 8V",
        roller
            .setVoltage(0, 8)
            .alongWith(Commands.run(() -> CoralVisualizer.takeAutoCoral()))
            .ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Roller/Run Intake Roller 8V",
        roller
            .setVoltage(8, 0)
            .alongWith(Commands.run(() -> CoralVisualizer.takeAutoCoral()))
            .ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Roller/Stop Both Rollers",
        roller
            .setVoltage(0)
            .alongWith(Commands.run(() -> CoralVisualizer.takeAutoCoral()))
            .ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Roller/Run Arbitrary Voltage", roller.setTestVoltage().ignoringDisable(true));

    SmartDashboard.putData(
        "Diagnostic/Arm/Arm Arbitrary Voltage", arm.runTestVoltage().ignoringDisable(true));
    SmartDashboard.putData("Diagnostic/Arm/Arm Stop", arm.setVoltageState(0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Arm/Arm Naive Neutral (0 deg)",
        arm.setStateNaive(() -> 0.0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Arm/Arm Naive Down (-90 deg)",
        arm.setStateNaive(() -> Units.degreesToRadians(-90)).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Arm/Arm Naive Up (90 deg)",
        arm.setStateNaive(() -> Units.degreesToRadians(90)).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Arm/Arm Naive Arbitrary", arm.runTestPosition().ignoringDisable(true));

    SmartDashboard.putData(
        "Diagnostic/Strafe/Strafe Arbitrary Voltage",
        strafe.runTestVoltage().ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Strafe/Strafe Stop", strafe.setVoltageState(() -> 0.0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Strafe/Strafe Naive Min (0.0m)",
        strafe.setStateNaive(() -> 0.0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Strafe/Strafe Naive Max (~0.29m)",
        strafe.setStateNaive(() -> CoralStrafeConstants.MAX_HEIGHT).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Strafe/Strafe Naive Arbitrary", strafe.runTestPosition().ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Strafe/Strafe Align with Reef", strafe.alignWithReef().ignoringDisable(true));
    SmartDashboard.putData("Diagnostic/Strafe/Home Strafe", strafe.home().ignoringDisable(true));

    SmartDashboard.putData(
        "Diagnostic/Elevator/Elevator Arbitrary Voltage",
        elevator.runTestVoltage().ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Elevator/Elevator Stop",
        elevator.setVoltageState(() -> 0.0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Elevator/Elevator Naive Min (0.0m)",
        elevator.setElevatorState(() -> 0.0).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Elevator/Elevator Naive Max (~0.69m)",
        elevator.setElevatorState(() -> ElevatorConstants.HARD_LIMIT_HEIGHT).ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Elevator/Elevator Naive Arbitrary",
        elevator.runTestPosition().ignoringDisable(true));
    SmartDashboard.putData(
        "Diagnostic/Elevator/Home Elevator", elevator.elevatorHomeCommand().ignoringDisable(true));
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
    out.addRoutine("Mid 1 Coral", () -> AutoPathHelper.BasicAutoTriggers(drive, "Mid Coral", 1));
    out.addCmd(
        "Leave 1 Coral",
        () ->
            Commands.waitSeconds(3).andThen(AutoPathHelper.choreoCommand(drive, "Leave 1 Coral")));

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
}

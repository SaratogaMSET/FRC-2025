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
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.AlgaeConstants.AlgaePivot;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;
import frc.robot.SuperStructure.SuperStructureState;
import frc.robot.commands.Autos.AutoPathHelper;
import frc.robot.commands.Autos.AutoPathHelper.BranchLocation;
import frc.robot.commands.Autos.AutoPathHelper.CoralCycle;
import frc.robot.commands.Autos.AutoPathHelper.IntakeLocation;
import frc.robot.commands.Autos.AutoPathHelper.ScoringLevel;
import frc.robot.commands.Autos.AutoPathHelper.StartLocation;
import frc.robot.commands.Coral.CoralCommands;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Algae.AlgaeClaw.AlgaeClawIOSim;
import frc.robot.subsystems.Algae.AlgaeClaw.AlgaeClawSubsystem;
import frc.robot.subsystems.Algae.AlgaeClaw.AlgaeClawVisualizer;
import frc.robot.subsystems.Algae.AlgaePivot.AlgaePivotIOSim;
import frc.robot.subsystems.Algae.AlgaePivot.AlgaePivotSubsystem;
import frc.robot.subsystems.Algae.AlgaePivot.AlgaePivotVisualizer;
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
import frc.robot.subsystems.Hang.Hang;
import frc.robot.subsystems.Hang.HangIOReal;
import frc.robot.subsystems.Hang.HangIOSim;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntakeIOReal;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntakeIOSim;
import frc.robot.subsystems.Intake.Roller.Roller;
import frc.robot.subsystems.Intake.Roller.RollerIOReal;
import frc.robot.subsystems.Intake.Roller.RollerIOSim;
import frc.robot.subsystems.LEDs.LEDs;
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
  public final Hang hang;
  public final LEDs led;
  public final AlgaeClawSubsystem claw;
  public final AlgaePivotSubsystem pivot;
  public final AlgaePivotVisualizer sim;

  // Dashboard inputs
  private final AutoChooser autoChooser;
  public final SuperStructure superstructure;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    switch (Constants.currentMode) {
      case REAL:
        claw = new AlgaeClawSubsystem(null);
        pivot = new AlgaePivotSubsystem(null);
        arm = new Arm(new ArmIOReal());
        strafe = new Strafe(new StrafeIOReal());
        groundIntake = new GroundIntake(new GroundIntakeIOReal());
        roller = new Roller(new RollerIOReal());
        elevator = new Elevator(new ElevatorIOReal());
        hang = new Hang(new HangIOReal());
        led = new LEDs();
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
        claw = new AlgaeClawSubsystem(new AlgaeClawIOSim());
        pivot = new AlgaePivotSubsystem(new AlgaePivotIOSim());
        arm = new Arm(new ArmIOSim());
        strafe = new Strafe(new StrafeIOSim());
        groundIntake = new GroundIntake(new GroundIntakeIOSim());
        roller = new Roller(new RollerIOSim());
        elevator = new Elevator(new ElevatorIOSim());
        hang = new Hang(new HangIOSim());
        led = new LEDs();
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
        claw = null;
        pivot = null;
        arm = null;
        strafe = null;
        groundIntake = null;
        roller = null;
        elevator = null;
        hang = null;
        led = null;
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

    sim = new AlgaePivotVisualizer(pivot);
    pivot.setDefaultCommand(pivot.holdArmPosition());
    AlgaeClawVisualizer.setRobotPoseSupplier(() -> drive.getPose());

    SmartDashboard.putData("Arm 0", pivot.setArmPosition(() -> 0).withName("Arm 0"));
    SmartDashboard.putData("Arm 90", pivot.setArmPosition(() -> 90).withName("Arm 90"));
    SmartDashboard.putData("Arm 180", pivot.setArmPosition(() -> 180).withName("Arm 180"));
    SmartDashboard.putData("Arm 135", pivot.setArmPosition(() -> 135).withName("Arm 135"));

    SmartDashboard.putData(
        "Pre-Load",
        Commands.sequence(
                pivot
                    .setArmPosition(() -> AlgaePivot.INTAKE_ANGLE_DEGREES)
                    .until(
                        () -> {
                          double current = Units.radiansToDegrees(pivot.inputs().currentAngleRad);
                          double goal = AlgaePivot.INTAKE_ANGLE_DEGREES;
                          return Math.abs(current - goal) < 5.0;
                        }),
                claw.simPreLoad())
            .withName("Pre-Load"));
    // TODO: Not Tested
    SmartDashboard.putData(
        "Algae Intake",
        Commands.sequence(
                pivot
                    .setArmPosition(() -> AlgaePivot.INTAKE_ANGLE_DEGREES)
                    .until(
                        () -> {
                          double current = Units.radiansToDegrees(pivot.inputs().currentAngleRad);
                          double goal = AlgaePivot.INTAKE_ANGLE_DEGREES;
                          return Math.abs(current - goal) < 5.0;
                        }),
                claw.simIntakeCommand())
            .withName(" Algae Intake"));

    // TODO: Not Tested
    SmartDashboard.putData(
        "Algae Linear Launcher",
        Commands.sequence(
                pivot.setArmPosition(() -> AlgaePivot.DEFAULT_LAUNCH_ANGLE_DEGREES),
                claw.simLinearLaunchCommand(0))
            .withName("Sim Algae Linear Launcher"));
    // TODO: Not Tested
    SmartDashboard.putData(
        "Algae Launcher",
        Commands.sequence(
                pivot.setArmPosition(() -> AlgaeClawVisualizer.calculateLauncherAngle()),
                claw.simLaunchCommand(Constants.Gravity.SARATOGA, 0))
            .withName("Sim Algae Launcher"));

    SmartDashboard.putData(
        "Reset Algae",
        Commands.runOnce(() -> AlgaeClawVisualizer.resetAlgae()).withName("Sim Reset Algae"));
    SmartDashboard.putData(
        "Clear Algae",
        Commands.runOnce(() -> AlgaeClawVisualizer.clearAlgae()).withName("Sim Clear Algae"));
    SmartDashboard.putData(
        "Add Algae",
        Commands.runOnce(() -> AlgaeClawVisualizer.addAlgae()).withName("Sim Add Algae"));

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

    SmartDashboard.putData("TestingCommands/Hang Subsystem Test 2V", hang.setVoltageState(2));
    SmartDashboard.putData("TestingCommands/Hang Subsystem Test Stop", hang.stop());
    SmartDashboard.putData("TestingCommands/Hang Subsystem Test -1V", hang.setVoltageState(-1));

    SmartDashboard.putData(
        groundIntake.setGroundIntakeState(GroundIntake.INTAKING).withName("Ground Intake Down"));

    SmartDashboard.putData(
        groundIntake.setGroundIntakeState(GroundIntake.STOW).withName("Ground Intake Up"));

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

    SmartDashboard.putData(
        "Hang Test",
        CoralCommands.moveAllWithoutCollision(
                elevator,
                strafe,
                arm,
                () -> CoralArmConstants.MAX_ANGLE,
                () -> CoralStrafeConstants.MAX_HEIGHT,
                0,
                isRobotHomed())
            .alongWith(groundIntake.setGroundIntakeState(GroundIntake.HANG)));

    SmartDashboard.putData(CoralCommands.homeStrafe(arm, strafe).withName("Home Arm"));

    SmartDashboard.putData(elevator.elevatorHomeCommand().withName("Home Elevator"));

    // Configure the button bindings
    configureButtonBindings();

    // Testing only
    arm.setBrakeMode(true);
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
    SmartDashboard.putData("Diag/Elevator move 0.5 meters", elevator.setElevatorState(() -> 0.5));
    SmartDashboard.putData("Diag/Elevator move 0.1 meters", elevator.setElevatorState(() -> 0.1));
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

    roller.setDefaultCommand(roller.setVoltage(0));

    // TODO: put this inside the state machine please.
    gunner.leftTrigger().whileTrue(unJam());

    arm.setDefaultCommand(arm.holdPosition());
    elevator.setDefaultCommand(elevator.holdPosition());
    strafe.setDefaultCommand(strafe.holdCommand());
    hang.setDefaultCommand(hang.stop());
    groundIntake.setDefaultCommand(groundIntake.setGroundIntakeState(GroundIntake.STOW));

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
    // controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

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

    controller.x().whileTrue(DriveCommands.goToBranch(drive, () -> superstructure.branch));
  }

  public boolean isRobotHomed() {
    return (superstructure.getState() == SuperStructureState.IDLE
            && elevator.isHomed()
            && strafe.isHomed())
        || Robot.isSimulation();
  }

  public Command waitUntilHomed() {
    return Commands.waitUntil(this::isRobotHomed);
  }

  public AutoChooser buildAutoChooser() {

    AutoChooser out = new AutoChooser();

    CoralCycle rightE = new CoralCycle(BranchLocation.E, ScoringLevel.L4, IntakeLocation.PRELOAD);
    CoralCycle rightF = new CoralCycle(BranchLocation.F, ScoringLevel.L4, IntakeLocation.PRELOAD);

    CoralCycle EDescore =
        new CoralCycle(BranchLocation.E, ScoringLevel.DESCORE_ALGAE, IntakeLocation.NONE);
    CoralCycle IDescore =
        new CoralCycle(BranchLocation.I, ScoringLevel.DESCORE_ALGAE, IntakeLocation.NONE);

    CoralCycle leftI = new CoralCycle(BranchLocation.I, ScoringLevel.L4, IntakeLocation.PRELOAD);
    CoralCycle leftJ = new CoralCycle(BranchLocation.J, ScoringLevel.L4, IntakeLocation.PRELOAD);

    CoralCycle middleG = new CoralCycle(BranchLocation.G, ScoringLevel.L4, IntakeLocation.PRELOAD);
    CoralCycle middleH = new CoralCycle(BranchLocation.H, ScoringLevel.L4, IntakeLocation.PRELOAD);

    CoralCycle rightC =
        new CoralCycle(BranchLocation.C, ScoringLevel.L4, IntakeLocation.ICE_CREAM_RIGHT);
    CoralCycle rightCStation =
        new CoralCycle(BranchLocation.C, ScoringLevel.L4, IntakeLocation.CORAL_STATION_RIGHT);
    CoralCycle leftL =
        new CoralCycle(BranchLocation.L, ScoringLevel.L4, IntakeLocation.ICE_CREAM_LEFT);
    CoralCycle leftAStation =
        new CoralCycle(BranchLocation.A, ScoringLevel.L4, IntakeLocation.CORAL_STATION_LEFT);
    CoralCycle leftLStation =
        new CoralCycle(BranchLocation.L, ScoringLevel.L4, IntakeLocation.CORAL_STATION_LEFT);
    CoralCycle leftK =
        new CoralCycle(BranchLocation.K, ScoringLevel.L4, IntakeLocation.ICE_CREAM_MIDDLE);
    CoralCycle leftKStation =
        new CoralCycle(BranchLocation.K, ScoringLevel.L4, IntakeLocation.CORAL_STATION_LEFT);
    CoralCycle rightD =
        new CoralCycle(BranchLocation.D, ScoringLevel.L4, IntakeLocation.ICE_CREAM_MIDDLE);
    CoralCycle rightDStation =
        new CoralCycle(BranchLocation.D, ScoringLevel.L4, IntakeLocation.CORAL_STATION_RIGHT);

    // Set up SysId routines.
    // out.addCmd(
    //     "Drive Wheel Radius Characterization",
    //     () -> DriveCommands.wheelRadiusCharacterization(drive));
    // out.addCmd(
    //     "Drive Simple FF Characterization", () ->
    // DriveCommands.feedforwardCharacterization(drive));
    // out.addCmd(
    //     "Drive SysId (Quasistatic Forward)",
    //     () -> drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    // out.addCmd(
    //     "Drive SysId (Quasistatic Reverse)",
    //     () -> drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    // out.addCmd(
    //     "Drive SysId (Dynamic Forward)", () ->
    // drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    // out.addCmd(
    //     "Drive SysId (Dynamic Reverse)", () ->
    // drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));
    out.addCmd("Leave 1 Coral", () -> AutoPathHelper.choreoCommand(drive, "Leave 1 Coral"));

    out.addCmd(
        "Right 1 Coral",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, rightE)));
    out.addCmd(
        "Right 1 Coral + Descore",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, rightE, EDescore)));
    out.addCmd(
        "Left 1 Coral + Descore",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, leftI, IDescore)));

    out.addCmd(
        "Right 2 Coral IceCream",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, rightE, rightC)));

    out.addCmd(
        "Alternate Right 2 Coral IceCream",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, rightF, rightC)));

    out.addCmd(
        "Right 2 Coral Station",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, rightE, rightCStation)));

    out.addCmd(
        "Right 3 Coral Station",
        () ->
            waitUntilHomed()
                .andThen(AutoPathHelper.repulsorAuto(drive, rightE, rightCStation, rightDStation)));

    out.addCmd(
        "Left 1 Coral", () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, leftI)));

    out.addCmd(
        "Left 2 Coral IceCream",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, leftI, leftL)));

    out.addCmd(
        "Alternate Left 2 Coral IceCream",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, leftJ, leftL)));

    out.addCmd(
        "Left 2 Coral Station",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, leftI, leftLStation)));

    out.addCmd(
        "Left 3 Coral Station",
        () ->
            waitUntilHomed()
                .andThen(AutoPathHelper.repulsorAuto(drive, leftI, leftLStation, leftKStation)));

    out.addCmd(
        "Middle 1 Coral",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, middleH)));

    out.addCmd(
        "Alternate Middle 1 Coral",
        () -> waitUntilHomed().andThen(AutoPathHelper.repulsorAuto(drive, middleG)));

    out.addRoutine(
        "Test Choreo Autos",
        () -> AutoPathHelper.fullChoreoAuto(drive, StartLocation.LEFT_START, leftI, leftAStation));

    // out.addRoutine(
    //     "Test Choreo Autos",
    //     () -> AutoPathHelper.fullChoreoAuto(drive, StartLocation.LEFT_START, leftI, leftL));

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

  public Command unJam() {
    return new SequentialCommandGroup(
            groundIntake.setStateUntilAtPosition(GroundIntake.STOW),
            roller.setVoltageUntilInterrupt(0, -Roller.INTAKE_FEEDER_VOLTAGE).withTimeout(0.5),
            groundIntake.setStateUntilAtPosition(GroundIntake.INTAKING),
            roller.setVoltageUntilInterrupt(0, Roller.INTAKE_FEEDER_VOLTAGE).withTimeout(0.5))
        .repeatedly();
  }
}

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
import frc.robot.commands.Autos.AutoPathHelper.BranchLocation;
import frc.robot.commands.Autos.AutoPathHelper.CoralCycle;
import frc.robot.commands.Autos.AutoPathHelper.IntakeLocation;
import frc.robot.commands.Autos.AutoPathHelper.ScoringLevel;
import frc.robot.commands.Autos.AutoPathHelper.StartLocation;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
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

  public final Vision vision;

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

    System.out.println("Superstructure Init");
    // Set up auto routines
    AutoPathHelper.createFactory(drive);
    autoChooser = buildAutoChooser();
    SmartDashboard.putData("AutoChooser", autoChooser);

    // Configure the button bindings
    configureButtonBindings();

    // Testing only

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

    // Gunner drives robot relative
    gunner
        .axisGreaterThan(1, 0.1)
        .or(gunner.axisLessThan(1, -0.1))
        .or(gunner.axisGreaterThan(0, 0.1))
        .or(gunner.axisLessThan(0, -0.1))
        .whileTrue(
            DriveCommands.robotRelativeDrive(
                drive, () -> -gunner.getLeftY() / 3, () -> -gunner.getLeftX() / 2, () -> 0));

    // TODO: put this inside the state machine please.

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

    out.addCmd("Madtown Pookie", () -> AutoPathHelper.choreoCommand(drive, "Mihir_Path"));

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
}

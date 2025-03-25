package frc.robot.commands.Autos;

import choreo.Choreo;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.SuperStructure;
import frc.robot.SuperStructure.SuperStructureState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlipUtil;
import java.util.Optional;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class AutoPathHelper {
  private static AutoFactory autoFactory;
  private static SuperStructure ss;

  private static boolean intakeRequest;
  private static boolean prepCoralRequest;
  private static boolean scoreCoralRequest;
  private static int scoringLevel = 4;

  public static void createFactory(Drive swerve, SuperStructure ss) {
    if (autoFactory == null) {
      autoFactory =
          new AutoFactory(swerve::getPose, swerve::setPose, swerve::choreoController, true, swerve);
      autoFactory.bind("Intake", intake());
      autoFactory.bind("PrepCoral", prepCoral());
      autoFactory.bind("ScoreCoral", scoreCoral());
    }
    AutoPathHelper.ss = ss;
  }

  public static AutoFactory getFactory() {
    return autoFactory;
  }

  public static Command intake() {
    return new SequentialCommandGroup(
        new RepeatCommand(new InstantCommand(() -> intakeRequest = true))
            .until(() -> ss.getState() == SuperStructureState.INTAKE_GROUND_CORAL_STOP)
            .withTimeout(3),
        new InstantCommand(() -> intakeRequest = false));
  }

  public static Command prepCoral() {
    return new SequentialCommandGroup(
        new RepeatCommand(new InstantCommand(() -> prepCoralRequest = true))
            .until(() -> ss.getState() == SuperStructureState.PREP_SCORE_CORAL)
            .withTimeout(3),
        new InstantCommand(() -> prepCoralRequest = false));
  }

  public static Command scoreCoral() {
    return new SequentialCommandGroup(
        new RepeatCommand(new InstantCommand(() -> scoreCoralRequest = true))
            .until(() -> ss.getState() == SuperStructureState.SCORE_CORAL)
            .withTimeout(3),
        new InstantCommand(() -> scoreCoralRequest = false));
  }

  public static Command setScoringLevel(int newScoringLevel) {
    return new InstantCommand(() -> scoringLevel = newScoringLevel);
  }

  public static boolean getIntakeRequest() {
    return intakeRequest;
  }

  @AutoLogOutput
  public static boolean getPrepCoralRequest() {
    return prepCoralRequest;
  }

  public static boolean getScoreCoralRequest() {
    return scoreCoralRequest;
  }

  public static int getScoringLevel() {
    return scoringLevel;
  }

  /**
   * Creates a command to follow a Choreo trajectory.
   * Sets the robot's initial pose and then follows the trajectory.
   * This is a fundamental building block for creating autonomous routines.
   */
  public static Command choreoCommand(Drive swerve, String trajName) { 
    return new InstantCommand(() -> swerve.setPose(initialPose(trajName)))
        .andThen(autoFactory.trajectoryCmd(trajName));
  }

  // Variant that follows a specific split of a trajectory
  public static Command choreoCommand(Drive swerve, String trajName, int split) {
    return autoFactory.trajectoryCmd(trajName, split);
  }

  /**
   * Gets the initial pose from a trajectory.
   * Handles alliance flipping if on the red alliance.
   */
  public static Pose2d initialPose(Optional<Trajectory<SwerveSample>> fullPath) {
    if (fullPath.isPresent()) {
      return fullPath
          .get()
          .getInitialPose(
              DriverStation.getAlliance().isPresent()
                  && DriverStation.getAlliance().get() == Alliance.Red)
          .orElseGet(() -> Pose2d.kZero);
    } else {
      return new Pose2d();
    }
  }

  public static Pose2d initialPose(String trajName) {
    Optional<Trajectory<SwerveSample>> trajectory = Choreo.loadTrajectory(trajName);
    if (trajectory.isPresent()) return initialPose(trajectory);
    else return new Pose2d();
  }

  public static void trajLogger(Trajectory<SwerveSample> trajectory, Boolean atEndpoints) {
    Logger.recordOutput(
        "Choreo/Active Traj",
        trajectory.samples().stream()
            .map((SwerveSample s) -> AllianceFlipUtil.apply(s.getPose()))
            .toArray(Pose2d[]::new));
    // Logger.recordOutput("Choreo/Target Pose", trajectory.sampleAt(trajectory.time, false));
  }

  /**
   * Generates an array of AutoTrajectory objects from a base path name.
   * Used to create multi-part autonomous routines.
   * The naming convention expects paths like "Right Coral" which will be split into
   * "Right 1 Coral", "Right 2 Coral", etc.
   */
  private static AutoTrajectory[] generateTrajectoryList(
      String pathName, AutoRoutine routine, int coralCount) {
    AutoTrajectory[] list = new AutoTrajectory[coralCount];
    for (int i = 1; i <= coralCount; i++) {
      String regex = "[\\s]";
      String[] tempName = pathName.split(regex);
      String a = String.valueOf(i);
      String newPathName = tempName[0] + " " + a + " " + tempName[1];
      list[i - 1] = routine.trajectory(newPathName);
    }
    return list;
  }

  public static Command BasicAuto(Drive swerve, String pathName, int coralCount) {
    Command mergedPath = new WaitCommand(0);
    for (int i = 1; i <= coralCount; i++) {
      String regex = "[\\s]";
      String[] tempName = pathName.split(regex);
      String a = String.valueOf(i);
      String newPathName = tempName[0] + " " + a + " " + tempName[1];
      mergedPath = mergedPath.andThen(choreoCommand(swerve, newPathName));
      if (i != coralCount) mergedPath = mergedPath.andThen(new WaitCommand(1));
    }
    return mergedPath;
  }

  /**
   * Creates an autonomous routine with triggers between trajectory segments.
   * This is the main method for generating complex autonomous routines.
   * It creates a sequence of trajectories that trigger each other when completed.
   * The trajectories are executed in reverse order (from last to first).
   */
  public static AutoRoutine BasicAutoTriggers(Drive swerve, String pathName, int coralCount) {
    final AutoRoutine loop = autoFactory.newRoutine("mainAuto");
    int numberOfSplits = coralCount; // How many trajectories we have

    // Loop through splits backwards to find out triggers. Add bindings before starting loop.
    AutoTrajectory[] trajectories = generateTrajectoryList(pathName, loop, coralCount);
    for (int i = numberOfSplits - 1; i >= 0; i--) { 
      AutoTrajectory trajectory = trajectories[i];
      if (i != numberOfSplits - 1) {
        // When this trajectory is done, wait 2 seconds then start the next one
        trajectory.done().onTrue(new WaitCommand(1).andThen(trajectories[i + 1].cmd()));
      }
    }

    // When this trajectory is done, wait 2 seconds then start the next one
    loop.active()
        .onTrue(new InstantCommand(() -> swerve.setPose(trajectories[0].getInitialPose().get())));
    // Start first trajectory
    loop.active().onTrue(trajectories[0].cmd());
    return loop;
  }
 
  
}

package frc.robot.commands.Autos;

import choreo.Choreo;
import choreo.auto.AutoFactory;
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
import org.littletonrobotics.junction.Logger;

public class AutoPathHelper {
  private static AutoFactory autoFactory;
  private static SuperStructure ss;

  private static boolean intakeRequest;
  private static boolean scoreCoralRequest;
  private static int scoringLevel = 2;

  public static void createFactory(Drive swerve, SuperStructure ss) {
    if (autoFactory == null) {
      autoFactory =
          new AutoFactory(swerve::getPose, swerve::setPose, swerve::choreoController, true, swerve);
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

  public static Command scoreCoral() {
    return new SequentialCommandGroup(
        new RepeatCommand(new InstantCommand(() -> scoreCoralRequest = true))
            .until(() -> ss.getState() == SuperStructureState.IDLE)
            .withTimeout(3),
        new InstantCommand(() -> scoreCoralRequest = false));
  }

  public static Command setScoringLevel(int newScoringLevel) {
    return new InstantCommand(() -> scoringLevel = newScoringLevel);
  }

  public static boolean getIntakeRequest() {
    return intakeRequest;
  }

  public static boolean getScoreCoralRequest() {
    return scoreCoralRequest;
  }

  public static int getScoringLevel() {
    return scoringLevel;
  }

  public static Command choreoCommand(Drive swerve, String trajName) { //
    return new InstantCommand(() -> swerve.setPose(initialPose(trajName)))
        .andThen(autoFactory.trajectoryCmd(trajName));
  }

  public static Command choreoCommand(Drive swerve, String trajName, int split) {
    return autoFactory.trajectoryCmd(trajName, split);
  }

  public static Pose2d initialPose(Optional<Trajectory<SwerveSample>> fullPath) {
    return fullPath
        .get()
        .getInitialPose(
            DriverStation.getAlliance().isPresent()
                && DriverStation.getAlliance().get() == Alliance.Red)
        .get();
  }

  public static Pose2d initialPose(String trajName) {
    return initialPose(Choreo.loadTrajectory(trajName));
  }

  public static void trajLogger(Trajectory<SwerveSample> trajectory, Boolean atEndpoints) {
    Logger.recordOutput(
        "Choreo/Active Traj",
        trajectory.samples().stream()
            .map((SwerveSample s) -> AllianceFlipUtil.apply(s.getPose()))
            .toArray(Pose2d[]::new));

    // Logger.recordOutput("Choreo/Target Pose", trajectory.sampleAt(trajectory.time, false));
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
}

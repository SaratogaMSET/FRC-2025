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
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlipUtil;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class AutoPathHelper {
  private static AutoFactory autoFactory;

  public static void createFactory(Drive swerve) {
    if (autoFactory == null) {
      autoFactory =
          new AutoFactory(swerve::getPose, swerve::setPose, swerve::choreoController, true, swerve);
    }
  }

  public static AutoFactory getFactory() {
    return autoFactory;
  }

  public static Command aimAutonomous() {
    return new WaitCommand(0);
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

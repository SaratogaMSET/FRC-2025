package frc.robot.commands.Autos;

import choreo.Choreo;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.FieldConstants;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.LabeledTrajectory;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;

public class AutoPathHelper {
  private static AutoFactory autoFactory;

  public static enum StartLocation {
    LEFT_START,
    RIGHT_START
  }

  public static Pose2d coral =
      new Pose2d(
          FieldConstants.fieldLength
              - FieldConstants.CoralStation.leftStationScoringPosition.getX(),
          FieldConstants.CoralStation.leftStationScoringPosition.getY(),
          new Rotation2d(Math.random() * 2 * Math.PI));
  @Getter private static Pose2d rightStart = initialPose(StartLocation.RIGHT_START.toString());
  @Getter private static Pose2d leftStart = initialPose(StartLocation.LEFT_START.toString());

  public static void createFactory(Drive swerve) {
    Logger.recordOutput("Debug/Starting Right", rightStart);
    Logger.recordOutput("Debug/Starting Left", leftStart);

    if (autoFactory == null) {
      autoFactory =
          new AutoFactory(swerve::getPose, swerve::setPose, swerve::choreoController, true, swerve);
    }
  }

  public static AutoFactory getFactory() {
    return autoFactory;
  }

  // -------- Basic Choreo helpers --------

  public static Command choreoCommand(Drive swerve, String trajName) {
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

  private static AutoTrajectory[] generateTrajectoryList(
      String pathName, AutoRoutine routine, int segmentCount) {
    AutoTrajectory[] list = new AutoTrajectory[segmentCount];
    for (int i = 1; i <= segmentCount; i++) {
      String regex = "[\\s]";
      String[] tempName = pathName.split(regex);
      String a = String.valueOf(i);
      String newPathName = tempName[0] + " " + a + " " + tempName[1];
      list[i - 1] = routine.trajectory(newPathName);
    }
    return list;
  }

  // -------- Simple autos using a repeated path pattern --------

  public static Command BasicAuto(Drive swerve, String pathName, int segmentCount) {
    Command mergedPath = new WaitCommand(0);
    for (int i = 1; i <= segmentCount; i++) {
      String regex = "[\\s]";
      String[] tempName = pathName.split(regex);
      String a = String.valueOf(i);
      String newPathName = tempName[0] + " " + a + " " + tempName[1];
      mergedPath = mergedPath.andThen(choreoCommand(swerve, newPathName));
      if (i != segmentCount) mergedPath = mergedPath.andThen(new WaitCommand(1));
    }
    return mergedPath;
  }

  public static AutoRoutine BasicAutoTriggers(Drive swerve, String pathName, int segmentCount) {
    final AutoRoutine loop = autoFactory.newRoutine("mainAuto");
    int numberOfSplits = segmentCount; // How many trajectories we have
    AutoTrajectory[] trajectories = generateTrajectoryList(pathName, loop, segmentCount);
    for (int i = numberOfSplits - 1; i >= 0; i--) { // Loop through splits backwards
      AutoTrajectory trajectory = trajectories[i];
      if (i != numberOfSplits - 1) {
        trajectory.done().onTrue(new WaitCommand(2).andThen(trajectories[i + 1].cmd()));
      }
    }
    loop.active()
        .onTrue(new InstantCommand(() -> swerve.setPose(trajectories[0].getInitialPose().get())));
    // Start first trajectory
    loop.active().onTrue(trajectories[0].cmd());
    return loop;
  }

  // -------- Multi-path routine that just chains trajectories --------

  public static AutoRoutine choreoRoutine(Drive swerve, String... trajNames) {
    AutoRoutine routine = autoFactory.newRoutine("offseasonAuto");

    List<LabeledTrajectory> trajectories = new ArrayList<>();

    for (String trajName : trajNames) {
      AutoTrajectory traj = routine.trajectory(trajName);
      // Label is only informational now
      String label = trajName.contains("INTAKE") ? "intake" : "score";
      trajectories.add(new LabeledTrajectory(label, traj));
    }
    routine
        .active()
        .onTrue(
            new InstantCommand(
                    () ->
                        swerve.setPose(trajectories.get(0).getTrajectory().getInitialPose().get()))
                .andThen(trajectories.get(0).getTrajectory().cmd()));

    for (int i = 0; i < trajectories.size(); i++) {
      LabeledTrajectory lt = trajectories.get(i);

      if (i + 1 < trajectories.size()) {
        lt.getTrajectory().doneDelayed(.9).onTrue((trajectories.get(i + 1).getTrajectory().cmd()));
      }
    }
    return routine;
  }

  public static AutoRoutine choreo_repulsorRoutine(Drive swerve, String... trajNames) {
    Logger.recordOutput("AutoPathHelper/Repulsor?", false);

    AutoRoutine routine = autoFactory.newRoutine("choreo_repulsorAuto");

    List<AutoTrajectory> trajectories = new ArrayList<>();

    for (String trajName : trajNames) {
      AutoTrajectory traj = routine.trajectory(trajName);
      trajectories.add(traj);
    }

    routine
        .active()
        .onTrue(
            new InstantCommand(() -> swerve.setPose(trajectories.get(0).getInitialPose().get()))
                .andThen(trajectories.get(0).cmd()));

    for (int i = 0; i < trajectories.size(); i++) {

      final int j = i;

      Command randomGen =
          new InstantCommand(
              () -> {
                coral =
                    new Pose2d(
                        FieldConstants.fieldLength
                            - FieldConstants.CoralStation.leftStationScoringPosition.getX(),
                        FieldConstants.CoralStation.leftStationScoringPosition.getY(),
                        new Rotation2d(Math.random() * 2 * Math.PI));
                if (j + 1 < trajectories.size()) {

                  Transform2d random =
                      new Transform2d(
                          2 * Math.random(),
                          2 * Math.random(),
                          new Rotation2d(Math.random() * 2 * Math.PI));

                  coral = coral.plus(random);

                  coral =
                      new Pose2d(
                          Math.min(coral.getX(), FieldConstants.fieldLength - 1.1),
                          Math.min(coral.getY(), FieldConstants.fieldWidth - 1.1),
                          coral.getRotation());
                  Logger.recordOutput(
                      "AutoPathHelper/Coral Positions",
                      new Pose3d(
                          coral.getX(), coral.getY(), 0.058, new Rotation3d(coral.getRotation())));
                }
              });
      trajectories
          .get(j)
          .done()
          .onTrue(
              new InstantCommand(() -> Logger.recordOutput("AutoPathHelper/Repulsor?", true)).andThen(randomGen));

      if (j + 1 < trajectories.size()) {
        trajectories
            .get(j)
            .doneDelayed(.8)
            .onTrue(
                new InstantCommand(
                        () -> {
                          Logger.recordOutput("AutoPathHelper/Repulsor?", true);
                        })
                    .andThen(new DriveToPose(swerve, () -> coral, () -> true, 0.02, 1.0))
                    .andThen(
                        new InstantCommand(
                            () -> Logger.recordOutput("AutoPathHelper/Coral Positions", new Pose3d())))
                    .andThen(
                        new DriveToPose(
                            swerve,
                            () -> trajectories.get(j + 1).getInitialPose().get(),
                            () -> true,
                            3.8,
                            62.25))
                    .andThen(
                        new InstantCommand(
                                () -> {
                                  Logger.recordOutput("AutoPathHelper/Repulsor?", false);
                                })
                            .andThen(trajectories.get(j + 1).cmd())));

        coral =
            new Pose2d(
                FieldConstants.fieldLength
                    - FieldConstants.CoralStation.leftStationScoringPosition.getX(),
                FieldConstants.CoralStation.leftStationScoringPosition.getY(),
                new Rotation2d(Math.random() * 2 * Math.PI));
      }
    }

    return routine;
  }
}

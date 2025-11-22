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
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.FieldConstants;
import frc.robot.FieldConstants.CoralStation;
import frc.robot.FieldConstants.StagingPositions;
import frc.robot.SuperStructure;
import frc.robot.SuperStructure.BranchSelection;
import frc.robot.SuperStructure.SuperStructureState;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.LabeledTrajectory;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import lombok.Getter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class AutoPathHelper {
  private static AutoFactory autoFactory;
  private static SuperStructure ss;

  private static boolean intakeRequest;
  private static boolean prepCoralRequest;
  private static boolean scoreCoralRequest;
  private static boolean finishAlgaeDescoreRequest;
  private static ScoringLevel scoringLevel = ScoringLevel.L4;

  private static double intakeDriveSpeed = 1.0;

  public record CoralCycle(BranchLocation branch, ScoringLevel level, IntakeLocation intakeLoc) {}

  @Getter private static Pose2d rightStart = initialPose(StartLocation.RIGHT_START.toString());
  @Getter private static Pose2d leftStart = initialPose(StartLocation.LEFT_START.toString());

  public static Pose2d coral =
      new Pose2d(
          FieldConstants.fieldLength
              - FieldConstants.CoralStation.leftStationScoringPosition.getX(),
          FieldConstants.CoralStation.leftStationScoringPosition.getY(),
          new Rotation2d(Math.random() * 2 * Math.PI));

  public static enum ScoringLevel {
    L1(1),
    L2(2),
    L3(3),
    L4(4),
    DESCORE_ALGAE(5),
    DESCORE_ALG_HIGH(-1),
    DESCORE_ALG_LOW(-2);

    private final int value;

    ScoringLevel(int value) {
      this.value = value;
    }

    public int getValue() {
      return value;
    }
  }

  public static enum BranchLocation {
    A(1),
    B(0),
    C(11),
    D(10),
    E(9),
    F(8),
    G(6),
    H(7),
    I(5),
    J(4),
    K(3),
    L(2);

    private final int value;

    BranchLocation(int value) {
      this.value = value;
    }

    public int getValue() {
      return value;
    }

    public static BranchLocation convertFromString(String string) {
      for (BranchLocation branch : values()) {
        if (branch.toString().equals(string)) {
          return branch;
        }
      }
      return A;
    }
  }

  public static enum IntakeLocation {
    ICE_CREAM_LEFT(
        StagingPositions.leftIceCream.transformBy(
            new Transform2d(0, -0.3, new Rotation2d(Math.PI)))),
    ICE_CREAM_MIDDLE(
        StagingPositions.middleIceCream.transformBy(
            new Transform2d(0, 0, new Rotation2d(Math.PI)))),
    ICE_CREAM_RIGHT(
        StagingPositions.rightIceCream.transformBy(
            new Transform2d(0, 0.3, new Rotation2d(Math.PI)))),
    CORAL_STATION_LEFT(CoralStation.leftStationScoringPosition),
    CORAL_STATION_RIGHT(CoralStation.rightStationScoringPosition),
    PRELOAD(new Pose2d()),
    NONE(new Pose2d());

    private final Pose2d position;

    IntakeLocation(Pose2d position) {
      this.position = position;
    }

    public Pose2d getPosition() {
      return position;
    }

    public boolean emptyPose() {
      return this == NONE || this == PRELOAD;
    }
  }

  public static enum StartLocation {
    LEFT_START,
    RIGHT_START
  }

  public static void createFactory(Drive swerve, SuperStructure ss) {
    Logger.recordOutput("Debug/Starting Right", rightStart);
    Logger.recordOutput("Debug/Starting Left", leftStart);
    Logger.recordOutput("Choreo_Repulsor/Coral Position ", coral);

    if (autoFactory == null) {
      autoFactory =
          new AutoFactory(swerve::getPose, swerve::setPose, swerve::choreoController, true, swerve);
      autoFactory.bind("Intake", intake());
      // Coral scoring-related actions disabled:
      // autoFactory.bind("PrepCoral", prepCoral());
      // autoFactory.bind("ScoreCoral", scoreCoral());
    }

    AutoPathHelper.ss = ss;
    Logger.recordOutput(
        "AutoPathHelper/IntakeLocations",
        List.of(IntakeLocation.values()).stream()
            .map(IntakeLocation::getPosition)
            .toArray(Pose2d[]::new));
  }

  public static AutoFactory getFactory() {
    return autoFactory;
  }

  public static Command intake() {
    return new SequentialCommandGroup(
        new InstantCommand(() -> intakeRequest = true),
        Commands.waitUntil(() -> ss.getState() == SuperStructureState.INTAKE_CORAL_STOP)
            .withTimeout(2.5),
        new InstantCommand(() -> intakeRequest = false));
  }

  // ==== CORAL SCORING REQUEST COMMANDS DISABLED ====

  public static Command prepCoral() {
    // Coral scoring prep disabled:
    // return new SequentialCommandGroup(
    //     new RepeatCommand(new InstantCommand(() -> prepCoralRequest = true))
    //         .until(() -> ss.getState() == SuperStructureState.PREP_SCORE_CORAL)
    //         .withTimeout(1.5),
    //     new InstantCommand(() -> prepCoralRequest = false));
    return Commands.none();
  }

  public static Command scoreCoral() {
    // Coral scoring command disabled:
    // return new SequentialCommandGroup(
    //     new RepeatCommand(new InstantCommand(() -> scoreCoralRequest = true))
    //         .until(() -> ss.getState() == SuperStructureState.SCORE_CORAL)
    //         .withTimeout(1.5),
    //     new InstantCommand(() -> scoreCoralRequest = false));
    return Commands.none();
  }

  public static Command finishDescore() {
    // Algae descore + coral interaction disabled:
    // return Commands.run(() -> finishAlgaeDescoreRequest = true)
    //     .until(() -> ss.getState() == SuperStructureState.IDLE)
    //     .withTimeout(3)
    //     .andThen(new InstantCommand(() -> finishAlgaeDescoreRequest = false));
    return Commands.none();
  }

  public static Command setScoringLevel(ScoringLevel newScoringLevel) {
    // scoringLevel = newScoringLevel; // Coral scoring level changes disabled.
    return Commands.none();
  }

  public static boolean getIntakeRequest() {
    return intakeRequest;
  }

  @AutoLogOutput
  public static boolean getPrepCoralRequest() {
    // return prepCoralRequest;
    return false;
  }

  public static boolean getScoreCoralRequest() {
    // return scoreCoralRequest;
    return false;
  }

  public static boolean getFinishAlgaeDescoreRequest() {
    // return finishAlgaeDescoreRequest;
    return false;
  }

  public static int getScoringLevel() {
    return scoringLevel.getValue();
  }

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

  private static ArrayList<String> generateLocationList(
      StartLocation startLoc, CoralCycle... cycles) {
    ArrayList<String> trajNames = new ArrayList<>();

    trajNames.add(startLoc.toString());
    System.out.println(startLoc.toString());

    for (CoralCycle cycle : cycles) {
      if (cycle.intakeLoc().emptyPose() == false) {
        trajNames.add(cycle.intakeLoc().toString());
      }

      trajNames.add(cycle.branch().toString());
      System.out.println(cycle.branch().toString());
    }
    return trajNames;
  }

  private static AutoTrajectory[] generateTrajectoryList(
      AutoRoutine routine, StartLocation startLoc, CoralCycle... cycles) {
    ArrayList<String> trajNames = generateLocationList(startLoc, cycles);

    ArrayList<AutoTrajectory> list = new ArrayList<>();
    for (int i = 0; i < trajNames.size() - 1; i++) {
      list.add(routine.trajectory(trajNames.get(i) + " to " + trajNames.get(i + 1)));
      System.out.println(trajNames.get(i) + " to " + trajNames.get(i + 1));
    }

    return list.toArray(new AutoTrajectory[0]);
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

  public static AutoRoutine BasicAutoTriggers(Drive swerve, String pathName, int coralCount) {
    final AutoRoutine loop = autoFactory.newRoutine("mainAuto");
    int numberOfSplits = coralCount; // How many trajectories we have
    AutoTrajectory[] trajectories = generateTrajectoryList(pathName, loop, coralCount);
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

  public static AutoRoutine choreoRoutine(Drive swerve, String... trajNames) {
    AutoRoutine routine = autoFactory.newRoutine("offseasonAuto");

    List<LabeledTrajectory> trajectories = new ArrayList<>();

    for (String trajName : trajNames) {
      AutoTrajectory traj = routine.trajectory(trajName);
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

      if (lt.getLabel().equals("intake")) {
        lt.getTrajectory().atTime("Intake").onTrue(intake());

      } else if (lt.getLabel().equals("score")) {
        // Coral scoring along path disabled:
        // lt.getTrajectory().atTimeBeforeEnd(0.5).onTrue(prepCoral().andThen(scoreCoral()));
      }
      if (i + 1 < trajectories.size()) {
        lt.getTrajectory().doneDelayed(.9).onTrue((trajectories.get(i + 1).getTrajectory().cmd()));
      }
    }
    return routine;
  }

  public static AutoRoutine choreo_repulsorRoutine(Drive swerve, String... trajNames) {
    Logger.recordOutput("Repulsor?", false);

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
                      "Coral Positions",
                      new Pose3d(
                          coral.getX(), coral.getY(), 0.058, new Rotation3d(coral.getRotation())));
                }
              });
      trajectories
          .get(j)
          .done()
          .onTrue(
              new InstantCommand(() -> Logger.recordOutput("Repulsor?", true))
                  // Coral scoring actions disabled here:
                  // .andThen(
                  //     new SequentialCommandGroup(
                  //             DriveCommands.goToBranchWithObstaclesRepulsor(
                  //                     swerve, () -> BranchSelection.RIGHT)
                  //                 .withTimeout(1.1))
                  //         .andThen(prepCoral())
                  //         .andThen(scoreCoral().withTimeout(0.3))
                  //         .andThen(randomGen)));
                  .andThen(randomGen));

      if (j + 1 < trajectories.size()) {
        trajectories
            .get(j)
            .doneDelayed(2.8)
            .onTrue(
                new InstantCommand(
                        () -> {
                          Logger.recordOutput("Repulsor?", true);
                        })
                    .andThen(
                        new DriveToPose(swerve, () -> coral, () -> true, 0.02, 1.0)
                            .deadlineFor(intake()))
                    .andThen(
                        new InstantCommand(
                            () -> Logger.recordOutput("Coral Positions", new Pose3d())))
                    .andThen(
                        new DriveToPose(
                                swerve,
                                () -> trajectories.get(j + 1).getInitialPose().get(),
                                () -> true,
                                3.8,
                                62.25)
                            .andThen(
                                new InstantCommand(
                                        () -> {
                                          Logger.recordOutput("Repulsor?", false);
                                        })
                                    .andThen(trajectories.get(j + 1).cmd()))));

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

  public static AutoRoutine fullChoreoAuto(
      Drive swerve, StartLocation startLoc, CoralCycle... cycles) {
    // Full coral-scoring auto disabled:
    // (original implementation walked trajectories, set scoring levels,
    //  and called driveAndScore / intake / etc.)
    final AutoRoutine loop = autoFactory.newRoutine("worldsAuto");
    return loop;
  }

  private static Pose2d getIntakingPosition(IntakeLocation intakeLocation) {
    return AllianceFlipUtil.applyRotational(intakeLocation.getPosition());
  }

  public static Pose2d getBranchScoringPosition(AutoPathHelper.BranchLocation branch) {
    return AllianceFlipUtil.applyRotational(Drive.getBranchScoreLocations().get(branch.getValue()));
  }

  public static Pose2d getFaceDescorePosition(BranchLocation branch) {
    return AllianceFlipUtil.applyRotational(
        Drive.getReefFaceCenterRobotPoseLocations().get(branch.getValue() / 2));
  }

  public static Pose2d getRepulsorIntermediatePosition(AutoPathHelper.BranchLocation branch) {
    return AllianceFlipUtil.applyRotational(
        Drive.getRepulsorIntermediateLocations().get(branch.getValue()));
  }

  public static Command repulsorAutoDriveOnly(Drive drive, CoralCycle... cycles) {
    int i = 0;
    SequentialCommandGroup out = new SequentialCommandGroup();
    for (CoralCycle cycle : cycles) {
      Logger.recordOutput(
          "RepulsorAutos/Auto Branch " + i, getBranchScoringPosition(cycle.branch()));
      Logger.recordOutput(
          "RepulsorAutos/Auto Intake Location " + i, getIntakingPosition(cycle.intakeLoc()));
      if (cycle.intakeLoc() != IntakeLocation.PRELOAD) {
        out.addCommands(
            new InstantCommand(() -> setScoringLevel(cycle.level())),
            new InstantCommand(
                () ->
                    ss.setBranchPosition(
                        cycle.branch().getValue() % 2 == 0
                            ? BranchSelection.RIGHT
                            : BranchSelection.LEFT)),
            new DriveToPose(drive, () -> getIntakingPosition(cycle.intakeLoc()), () -> true));
      }
      out.addCommands(
          new DriveToPose(drive, () -> getBranchScoringPosition(cycle.branch()), () -> false));
      i++;
    }
    return out;
  }

  public static Command repulsorAuto(Drive drive, CoralCycle... cycles) {
    // Full coral scoring + descore auto disabled:
    // original version controlled scoringLevel, intake, driveAndScore, descoreAlgae, etc.
    return new SequentialCommandGroup();
  }

  private static Command intakeAndDrive(Drive drive, CoralCycle cycle) {
    // This helper was only used by repulsorAuto (now disabled),
    // leaving implementation commented in case you re-enable later:
    // return new ParallelDeadlineGroup(
    //     Commands.waitUntil(
    //             () ->
    //                 EqualsUtil.GeomExtensions.epsilonEquals(
    //                     drive.getPose(),
    //                     getIntakingPosition(cycle.intakeLoc()),
    //                     2.5,
    //                     Units.degreesToRadians(90)))
    //         .andThen(intake()),
    //     Commands.runOnce(() -> intakeDriveSpeed = 1.0),
    //     Commands.waitUntil(
    //             () ->
    //                 EqualsUtil.GeomExtensions.epsilonEquals(
    //                     drive.getPose(),
    //                     getIntakingPosition(cycle.intakeLoc()),
    //                     0.8,
    //                     Units.degreesToRadians(90)))
    //         .andThen(Commands.runOnce(() -> intakeDriveSpeed = 0.1)),
    //     new DriveToPose(
    //         drive,
    //
    //         () -> getIntakingPosition(cycle.intakeLoc()),
    //         () -> true,
    //         () -> intakeDriveSpeed));
    return Commands.none();
  }

  private static Command driveAndScore(Drive drive, CoralCycle cycle) {
    return driveAndScore(drive, cycle.branch());
  }

  private static Command driveAndScore(Drive drive, BranchLocation branch) {
    // Coral scoring drive helper disabled:
    // return DriveCommands.scoreAtArbitraryPose(
    //         drive, () -> getBranchScoringPosition(branch), 2, true)
    //     .andThen(
    //         Commands.waitUntil(
    //                 () -> ss.getState() == SuperStructureState.INTERMEDIATE_SCORE_CORAL)
    //             .withTimeout(2))
    //     .andThen(
    //         new SequentialCommandGroup(
    //                 DriveCommands.robotRelativeDrive(drive, () -> 0, () -> 0.4, () -> 0)
    //                     .withTimeout(0.4),
    //                 DriveCommands.robotRelativeDrive(drive, () -> 0, () -> -0.2, () -> 0)
    //                     .withTimeout(0.1))
    //             .repeatedly()
    //             .until(() -> ss.getState() == SuperStructureState.SCORE_CORAL))
    //     .andThen(
    //         drive.run(() -> drive.stop()).until(() -> ss.getState() ==
    // SuperStructureState.IDLE));
    return Commands.none();
  }

  private static Command driveAndScore(Drive drive, BranchLocation branch, boolean repulsor) {
    // Coral scoring drive helper (repulsor version) disabled:
    // return DriveCommands.scoreAtArbitraryPose(
    //         drive, () -> getBranchScoringPosition(branch), 2, repulsor)
    //     .andThen(
    //         Commands.waitUntil(
    //                 () -> ss.getState() == SuperStructureState.INTERMEDIATE_SCORE_CORAL)
    //             .withTimeout(2))
    //     .andThen(
    //         new SequentialCommandGroup(
    //                 DriveCommands.robotRelativeDrive(drive, () -> 0, () -> 0.4, () -> 0)
    //                     .withTimeout(0.4),
    //                 DriveCommands.robotRelativeDrive(drive, () -> 0, () -> -0.2, () -> 0)
    //                     .withTimeout(0.1))
    //             .repeatedly()
    //             .until(() -> ss.getState() == SuperStructureState.SCORE_CORAL))
    //     .andThen(
    //         drive.run(() -> drive.stop()).until(() -> ss.getState() ==
    // SuperStructureState.IDLE));
    return Commands.none();
  }

  private static Command descoreAlgae(Drive drive, CoralCycle cycle) {
    // Algae descore routine disabled:
    // return DriveCommands.scoreAtArbitraryPose(
    //         drive, () -> getFaceDescorePosition(cycle.branch()), 2, true)
    //     .andThen(
    //         Commands.waitUntil(
    //                 () ->
    //                     RobotState.getInstance().getSuperStructureState()
    //                         == SuperStructureState.INTERMEDIATE_SCORE_CORAL)
    //             .andThen(
    //                 new WaitCommand(0.3),
    //                 DriveCommands.robotRelativeDrive(drive, () -> 0, () -> -0.6, () -> 0)
    //                     .withTimeout(1)
    //                     .andThen(finishDescore())));
    return Commands.none();
  }

  private static ScoringLevel descoreLocation(CoralCycle cycle) {
    // Coral descore level decision disabled:
    // return (cycle.level().getValue() / 2) % 2 == 0
    //     ? ScoringLevel.DESCORE_ALG_HIGH
    //     : ScoringLevel.DESCORE_ALG_LOW;
    return ScoringLevel.DESCORE_ALG_HIGH;
  }
}

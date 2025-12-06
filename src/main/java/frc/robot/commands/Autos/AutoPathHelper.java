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
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.FieldConstants;
import frc.robot.FieldConstants.CoralStation;
import frc.robot.FieldConstants.StagingPositions;
import frc.robot.RobotState;
import frc.robot.SuperStructure;
import frc.robot.SuperStructure.BranchSelection;
import frc.robot.SuperStructure.SuperStructureState;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.EqualsUtil;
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

  private static double highDrivetoPoseDistTolerance = 1.8;
  private static double highDrivetoPoseThetaTolerance = 32.25;
  private static double lowDrivetoPoseDistTolerance = 0.3;
  private static double lowDrivetoPoseThetaTolerance = 7.0;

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

    if (autoFactory == null) {
      autoFactory =
          new AutoFactory(swerve::getPose, swerve::setPose, swerve::choreoController, true, swerve);
      autoFactory.bind("Intake", intake());
      autoFactory.bind("PrepCoral", prepCoral());
      autoFactory.bind("ScoreCoral", scoreCoral());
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
            .withTimeout(2),
        new InstantCommand(() -> intakeRequest = false));
  }

  public static Command prepCoral() {
    return new SequentialCommandGroup(
        new RepeatCommand(new InstantCommand(() -> prepCoralRequest = true))
            .until(() -> ss.getState() == SuperStructureState.PREP_SCORE_CORAL)
            .withTimeout(1.5),
        new InstantCommand(() -> prepCoralRequest = false));
  }

  public static Command scoreCoral() {
    return new SequentialCommandGroup(
        new RepeatCommand(new InstantCommand(() -> scoreCoralRequest = true))
            .until(() -> ss.getState() == SuperStructureState.SCORE_CORAL)
            .withTimeout(1.5),
        new InstantCommand(() -> scoreCoralRequest = false));
  }

  public static Command finishDescore() {
    return Commands.run(() -> finishAlgaeDescoreRequest = true)
        .until(() -> ss.getState() == SuperStructureState.IDLE)
        .withTimeout(3)
        .andThen(new InstantCommand(() -> finishAlgaeDescoreRequest = false));
  }

  public static Command setScoringLevel(ScoringLevel newScoringLevel) {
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

  public static boolean getFinishAlgaeDescoreRequest() {
    return finishAlgaeDescoreRequest;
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
    record LabeledTrajectory(String label, AutoTrajectory trajectory) {}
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
                        swerve.setPose(trajectories.get(0).trajectory().getInitialPose().get()))
                .andThen(trajectories.get(0).trajectory().cmd()));

    for (int i = 0; i < trajectories.size(); i++) {
      LabeledTrajectory lt = trajectories.get(i);

      if (lt.label().equals("intake")) {
        lt.trajectory().atTime("Intake").onTrue(intake());

      } else if (lt.label().equals("score")) {
        lt.trajectory().atTimeBeforeEnd(0.5).onTrue(prepCoral().andThen(scoreCoral()));
      }
      if (i + 1 < trajectories.size()) {
        lt.trajectory().doneDelayed(.9).onTrue((trajectories.get(i + 1).trajectory().cmd()));
      }
    }
    return routine;
  }

  public static Command randomGen() {
    return new InstantCommand(
        () -> {
          coral =
              new Pose2d(
                  FieldConstants.fieldLength
                      - FieldConstants.CoralStation.leftStationScoringPosition.getX(),
                  FieldConstants.CoralStation.leftStationScoringPosition.getY(),
                  new Rotation2d(Math.random() * 2 * Math.PI));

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
        });
  }

  public static AutoRoutine choreoRepulsorRoutine(Drive swerve, String... trajNames) {
    Logger.recordOutput("AutoPathHelper/Repulsor?", false);
    Logger.recordOutput(
        "AutoPathHelper/Mihir1", new Translation2d(4.49 + Units.inchesToMeters(83 / 2.0), 4));
    Logger.recordOutput(
        "AutoPathHelper/Mihir2", new Translation2d(13.08 + Units.inchesToMeters(83 / 2.0), 4));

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

    for (int trajCycler = 0; trajCycler < trajectories.size(); trajCycler++) {

      final int j = trajCycler;

      trajectories
          .get(j)
          .done()
          .onTrue(
              new InstantCommand(() -> Logger.recordOutput("AutoPathHelper/Repulsor?", true))
                  .andThen(
                      new SequentialCommandGroup(
                              DriveCommands.goToBranchWithObstaclesRepulsor(
                                      swerve, () -> BranchSelection.RIGHT)
                                  .withTimeout(1.1))
                          .andThen(prepCoral())
                          .andThen(scoreCoral().withTimeout(0.3))
                          .andThen(randomGen())));

      if (j + 1 < trajectories.size()) {
        trajectories
            .get(j)
            .doneDelayed(2.8)
            .onTrue(
                new InstantCommand(
                        () -> {
                          Logger.recordOutput("AutoPathHelper/Repulsor?", true);
                        })
                    .andThen(
                        new DriveToPose(
                                swerve,
                                () ->
                                    new Pose2d(
                                        coral.getX(), coral.getY(), new Rotation2d(Math.PI - 2.33)),
                                () -> true,
                                lowDrivetoPoseDistTolerance,
                                lowDrivetoPoseThetaTolerance)
                            .andThen(intake()))
                    .andThen(
                        new InstantCommand(
                            () ->
                                Logger.recordOutput(
                                    "AutoPathHelper/Coral Positions", new Pose3d())))
                    .andThen(
                        new DriveToPose(
                                swerve,
                                () -> trajectories.get(j + 1).getInitialPose().get(),
                                () -> true,
                                highDrivetoPoseDistTolerance,
                                highDrivetoPoseThetaTolerance)
                            .andThen(
                                new InstantCommand(
                                        () -> {
                                          Logger.recordOutput("AutoPathHelper/Repulsor?", false);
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
    final AutoRoutine loop = autoFactory.newRoutine("worldsAuto");
    AutoTrajectory[] trajectories = generateTrajectoryList(loop, startLoc, cycles);
    ArrayList<String> locationList = generateLocationList(startLoc, cycles);
    int currentCyclePointer = cycles.length - 1;
    for (int i = trajectories.length - 1; i >= 0; i--) { // Loop through splits backwards
      AutoTrajectory trajectory = trajectories[i];
      // If it ends in a single alphabetical letter(it's a scoring location)
      if (locationList.get(i + 1).length() == 1) { // CoralLocation
        Command scoreAndNextTraj =
            setScoringLevel(cycles[currentCyclePointer].level)
                .andThen(
                    driveAndScore(
                        swerve, BranchLocation.convertFromString(locationList.get(i + 1)), true));
        if (i != trajectories.length - 1)
          scoreAndNextTraj = scoreAndNextTraj.andThen(trajectories[i + 1].cmd());
        trajectory.atTimeBeforeEnd(0.5).onTrue(scoreAndNextTraj);
        currentCyclePointer--;
      } else {
        if (i != trajectories.length - 1) {
          trajectory.active().onTrue(intake());
          trajectory.done().onTrue(new WaitCommand(0).andThen(trajectories[i + 1].cmd()));
        }
      }
    }
    loop.active()
        .onTrue(new InstantCommand(() -> swerve.setPose(trajectories[0].getInitialPose().get())));
    loop.active().onTrue(trajectories[0].cmd());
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
    int i = 0;
    SequentialCommandGroup out = new SequentialCommandGroup();
    out.addCommands(Commands.runOnce(() -> intakeRequest = false));
    for (CoralCycle cycle : cycles) {
      if (cycle.level == ScoringLevel.DESCORE_ALG_HIGH
          || cycle.level == ScoringLevel.DESCORE_ALG_LOW) continue;
      Logger.recordOutput(
          "RepulsorAutos/Auto Branch " + i, getBranchScoringPosition(cycle.branch()));
      Logger.recordOutput(
          "RepulsorAutos/Auto Intake Location " + i, getIntakingPosition(cycle.intakeLoc()));
      if (cycle.intakeLoc() != IntakeLocation.PRELOAD && cycle.intakeLoc != IntakeLocation.NONE) {
        out.addCommands(intakeAndDrive(drive, cycle));
      }
      if (cycle.level == ScoringLevel.DESCORE_ALGAE) {
        out.addCommands(setScoringLevel(descoreLocation(cycle)));
        out.addCommands(descoreAlgae(drive, cycle));
      } else {
        out.addCommands(setScoringLevel(cycle.level));
        out.addCommands(driveAndScore(drive, cycle));
      }
      i++;
    }
    return out;
  }

  private static Command intakeAndDrive(Drive drive, CoralCycle cycle) {
    return new ParallelDeadlineGroup(
        Commands.waitUntil(
                () ->
                    EqualsUtil.GeomExtensions.epsilonEquals(
                        drive.getPose(),
                        getIntakingPosition(cycle.intakeLoc()),
                        2.5,
                        Units.degreesToRadians(90)))
            .andThen(intake()),
        Commands.runOnce(() -> intakeDriveSpeed = 1.0),
        Commands.waitUntil(
                () ->
                    EqualsUtil.GeomExtensions.epsilonEquals(
                        drive.getPose(),
                        getIntakingPosition(cycle.intakeLoc()),
                        0.8,
                        Units.degreesToRadians(90)))
            .andThen(Commands.runOnce(() -> intakeDriveSpeed = 0.1)),
        new DriveToPose(
            drive,
            () -> getIntakingPosition(cycle.intakeLoc()),
            () -> true,
            () -> intakeDriveSpeed));
  }

  private static Command driveAndScore(Drive drive, CoralCycle cycle) {
    return driveAndScore(drive, cycle.branch());
  }

  private static Command driveAndScore(Drive drive, BranchLocation branch) {
    return DriveCommands.scoreAtArbitraryPose(
            drive, () -> getBranchScoringPosition(branch), 2, true)
        .andThen(
            Commands.waitUntil(() -> ss.getState() == SuperStructureState.INTERMEDIATE_SCORE_CORAL)
                .withTimeout(2))
        .andThen(
            new SequentialCommandGroup(
                    DriveCommands.robotRelativeDrive(drive, () -> 0, () -> 0.4, () -> 0)
                        .withTimeout(0.4),
                    DriveCommands.robotRelativeDrive(drive, () -> 0, () -> -0.2, () -> 0)
                        .withTimeout(0.1))
                .repeatedly()
                .until(() -> ss.getState() == SuperStructureState.SCORE_CORAL))
        .andThen(
            drive.run(() -> drive.stop()).until(() -> ss.getState() == SuperStructureState.IDLE));
  }

  private static Command driveAndScore(Drive drive, BranchLocation branch, boolean repulsor) {
    return DriveCommands.scoreAtArbitraryPose(
            drive, () -> getBranchScoringPosition(branch), 2, repulsor)
        .andThen(
            Commands.waitUntil(() -> ss.getState() == SuperStructureState.INTERMEDIATE_SCORE_CORAL)
                .withTimeout(2))
        .andThen(
            new SequentialCommandGroup(
                    DriveCommands.robotRelativeDrive(drive, () -> 0, () -> 0.4, () -> 0)
                        .withTimeout(0.4),
                    DriveCommands.robotRelativeDrive(drive, () -> 0, () -> -0.2, () -> 0)
                        .withTimeout(0.1))
                .repeatedly()
                .until(() -> ss.getState() == SuperStructureState.SCORE_CORAL))
        .andThen(
            drive.run(() -> drive.stop()).until(() -> ss.getState() == SuperStructureState.IDLE));
  }

  private static Command descoreAlgae(Drive drive, CoralCycle cycle) {
    return DriveCommands.scoreAtArbitraryPose(
            drive, () -> getFaceDescorePosition(cycle.branch()), 2, true)
        .andThen(
            Commands.waitUntil(
                    () ->
                        RobotState.getInstance().getSuperStructureState()
                            == SuperStructureState.INTERMEDIATE_SCORE_CORAL)
                .andThen(
                    new WaitCommand(0.3),
                    DriveCommands.robotRelativeDrive(drive, () -> 0, () -> -0.6, () -> 0)
                        .withTimeout(1)
                        .andThen(finishDescore())));
  }

  private static ScoringLevel descoreLocation(CoralCycle cycle) {
    return (cycle.level.getValue() / 2) % 2 == 0
        ? ScoringLevel.DESCORE_ALG_HIGH
        : ScoringLevel.DESCORE_ALG_LOW;
  }
}

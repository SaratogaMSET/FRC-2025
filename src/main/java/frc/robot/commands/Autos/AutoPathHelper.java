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

/**
 * A utility class to generate autonomous routines, manage Choreo trajectories, and coordinate
 * SuperStructure state changes (Intaking, Scoring) with Drivetrain movement.
 */
public class AutoPathHelper {
  private static AutoFactory autoFactory;
  private static SuperStructure ss;

  // Request flags used to communicate with the SuperStructure state machine
  private static boolean intakeRequest;
  private static boolean prepCoralRequest;
  private static boolean scoreCoralRequest;
  private static boolean finishAlgaeDescoreRequest;
  private static ScoringLevel scoringLevel = ScoringLevel.L4;

  // Tolerances for on-the-fly path generation
  private static double highDrivetoPoseDistTolerance = 1.8;
  private static double highDrivetoPoseThetaTolerance = 32.25;
  private static double lowDrivetoPoseDistTolerance = 0.3;
  private static double lowDrivetoPoseThetaTolerance = 7.0;

  private static double intakeDriveSpeed = 1.0;

  /** Represents a single cycle in an auto routine: Go to Branch -> Score Level -> Go to Intake. */
  public record CoralCycle(BranchLocation branch, ScoringLevel level, IntakeLocation intakeLoc) {}

  @Getter private static Pose2d rightStart = initialPose(StartLocation.RIGHT_START.toString());
  @Getter private static Pose2d leftStart = initialPose(StartLocation.LEFT_START.toString());

  // Randomized coral pose for simulation or dynamic testing
  public static Pose2d coral =
      new Pose2d(
          FieldConstants.fieldLength
              - FieldConstants.CoralStation.leftStationScoringPosition.getX(),
          FieldConstants.CoralStation.leftStationScoringPosition.getY(),
          new Rotation2d(Math.random() * 2 * Math.PI));

  /** Defines the vertical scoring height or algae removal action. */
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

  /**
   * Represents the specific branch on the Reef (A-L). Values correspond to indices in
   * FieldConstants/Drive lists.
   */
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

  /** Known locations on the field where game pieces can be acquired. */
  public static enum IntakeLocation {
    // Ice Cream locations are transformed to align the intake mechanism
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

  /**
   * Initializes the AutoFactory and binds trigger commands to Choreo markers. This must be called
   * during robot initialization.
   */
  public static void createFactory(Drive swerve, SuperStructure ss) {
    Logger.recordOutput("Debug/Starting Right", rightStart);
    Logger.recordOutput("Debug/Starting Left", leftStart);

    if (autoFactory == null) {
      autoFactory =
          new AutoFactory(swerve::getPose, swerve::setPose, swerve::choreoController, true, swerve);
      // Bind event markers in Choreo paths to these command sequences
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

  /** Sequence: Request Intake -> Wait for Stop signal -> Reset Request. */
  public static Command intake() {
    return new SequentialCommandGroup(
        new InstantCommand(() -> intakeRequest = true),
        Commands.waitUntil(() -> ss.getState() == SuperStructureState.INTAKE_CORAL_STOP)
            .withTimeout(2),
        new InstantCommand(() -> intakeRequest = false));
  }

  /** Sequence: Request Prep -> Wait for state confirmation -> Reset Request. */
  public static Command prepCoral() {
    return new SequentialCommandGroup(
        new RepeatCommand(new InstantCommand(() -> prepCoralRequest = true))
            .until(() -> ss.getState() == SuperStructureState.PREP_SCORE_CORAL)
            .withTimeout(1.5),
        new InstantCommand(() -> prepCoralRequest = false));
  }

  /** Sequence: Request Score -> Wait for state confirmation -> Reset Request. */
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

  // --- Getters for SuperStructure to read ---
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

  /** Creates a command to reset pose to trajectory start and run the path. */
  public static Command choreoCommand(Drive swerve, String trajName) {
    return new InstantCommand(() -> swerve.setPose(initialPose(trajName)))
        .andThen(autoFactory.trajectoryCmd(trajName));
  }

  public static Command choreoCommand(Drive swerve, String trajName, int split) {
    return autoFactory.trajectoryCmd(trajName, split);
  }

  /**
   * Extracts the initial pose from a trajectory. Handles Alliance flipping automatically based on
   * DriverStation data.
   */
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

  /**
   * Generates an array of trajectories by inserting an index into the path name. Example: if
   * pathName is "Start Branch", coralCount 2: 1. "Start 1 Branch" 2. "Start 2 Branch"
   */
  private static AutoTrajectory[] generateTrajectoryList(
      String pathName, AutoRoutine routine, int coralCount) {
    AutoTrajectory[] list = new AutoTrajectory[coralCount];
    for (int i = 1; i <= coralCount; i++) {
      String regex = "[\\s]"; // Split by whitespace
      String[] tempName = pathName.split(regex);
      String a = String.valueOf(i);
      // Reassemble: Part1 + Index + Part2
      String newPathName = tempName[0] + " " + a + " " + tempName[1];
      list[i - 1] = routine.trajectory(newPathName);
    }
    return list;
  }

  /**
   * Creates a list of string names for trajectories based on Start -> Intake -> Branch cycles. Used
   * to construct file names like "Start to A", "A to Station", etc.
   */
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

  /**
   * Generates AutoTrajectories by connecting the location list names. e.g., "Start to A", "A to
   * Station".
   */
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

  /**
   * Simple sequential auto: runs trajectory 1, waits, runs trajectory 2, etc. Uses the string
   * insertion logic (Space splitting) to find files.
   */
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
   * Constructs an AutoRoutine from splits using a reverse loop to chain `.done().onTrue()`. This
   * ensures trajectory N triggers trajectory N+1.
   */
  public static AutoRoutine BasicAutoTriggers(Drive swerve, String pathName, int coralCount) {
    final AutoRoutine loop = autoFactory.newRoutine("mainAuto");
    int numberOfSplits = coralCount; // How many trajectories we have
    AutoTrajectory[] trajectories = generateTrajectoryList(pathName, loop, coralCount);
    for (int i = numberOfSplits - 1; i >= 0; i--) { // Loop through splits backwards
      AutoTrajectory trajectory = trajectories[i];
      if (i != numberOfSplits - 1) {
        // Chain the current trajectory's completion to the start of the next one
        trajectory.done().onTrue(new WaitCommand(2).andThen(trajectories[i + 1].cmd()));
      }
    }
    loop.active()
        .onTrue(new InstantCommand(() -> swerve.setPose(trajectories[0].getInitialPose().get())));
    // Start first trajectory
    loop.active().onTrue(trajectories[0].cmd());
    return loop;
  }

  /**
   * Custom routine that looks for "INTAKE" in the filename to decide if it should trigger intake
   * logic or scoring logic.
   */
  public static AutoRoutine choreoRoutine(Drive swerve, String... trajNames) {
    AutoRoutine routine = autoFactory.newRoutine("offseasonAuto");
    // Local record to tag trajectories with their purpose based on filename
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
                    () -> swerve.setPose(trajectories.get(0).trajectory().getInitialPose().get()))
                .andThen(trajectories.get(0).trajectory().cmd()));

    for (int i = 0; i < trajectories.size(); i++) {
      LabeledTrajectory lt = trajectories.get(i);

      if (lt.label().equals("intake")) {
        // Trigger intake at specific marker
        lt.trajectory().atTime("Intake").onTrue(intake());

      } else if (lt.label().equals("score")) {
        // Trigger scoring prep 0.5s before end of path
        lt.trajectory().atTimeBeforeEnd(0.5).onTrue(prepCoral().andThen(scoreCoral()));
      }
      // Chain the next trajectory
      if (i + 1 < trajectories.size()) {
        lt.trajectory().doneDelayed(.9).onTrue((trajectories.get(i + 1).trajectory().cmd()));
      }
    }
    return routine;
  }

  /**
   * Randomizes the target coral position within the field bounds. Useful for testing dynamic
   * pathing or simulation.
   */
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
              new Pose3d(coral.getX(), coral.getY(), 0.058, new Rotation3d(coral.getRotation())));
        });
  }

  /**
   * Complex routine likely using potential fields or obstacle avoidance (Repulsor). Generates
   * dynamic pathing to a randomly generated coral position.
   */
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

      // On completion of a path segment, enable repulsor, go to branch, score, then randomize next
      // target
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
                        // Drive to the random coral pose to intake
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
                        // Drive to start of next pre-planned trajectory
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

        // Randomize for next cycle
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

  /**
   * Main Choreo Auto generator. Logic iterates BACKWARDS through the generated trajectories to
   * chain them together. It determines if a segment is "Intake" or "Score" based on the length of
   * the location string (single letter = Branch).
   */
  public static AutoRoutine fullChoreoAuto(
      Drive swerve, StartLocation startLoc, CoralCycle... cycles) {
    final AutoRoutine loop = autoFactory.newRoutine("worldsAuto");
    AutoTrajectory[] trajectories = generateTrajectoryList(loop, startLoc, cycles);
    ArrayList<String> locationList = generateLocationList(startLoc, cycles);
    int currentCyclePointer = cycles.length - 1;

    // Iterate backwards to set up triggers: Traj N triggers N+1
    for (int i = trajectories.length - 1; i >= 0; i--) {
      AutoTrajectory trajectory = trajectories[i];
      // If the destination name is 1 character (A, B, C...), it is a Branch/Scoring location
      if (locationList.get(i + 1).length() == 1) {
        Command scoreAndNextTraj =
            setScoringLevel(cycles[currentCyclePointer].level)
                .andThen(
                    driveAndScore(
                        swerve, BranchLocation.convertFromString(locationList.get(i + 1)), true));
        if (i != trajectories.length - 1)
          scoreAndNextTraj = scoreAndNextTraj.andThen(trajectories[i + 1].cmd());
        // Trigger scoring just before the trajectory ends
        trajectory.atTimeBeforeEnd(0.5).onTrue(scoreAndNextTraj);
        currentCyclePointer--;
      } else {
        // Otherwise, it's an intake trajectory
        if (i != trajectories.length - 1) {
          trajectory.active().onTrue(intake());
          trajectory.done().onTrue(new WaitCommand(0).andThen(trajectories[i + 1].cmd()));
        }
      }
    }
    // Setup initial pose and start the chain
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

  /**
   * Auto that only drives to locations (Score -> Intake) without interacting with game pieces.
   * Useful for tuning odometry or PID without SuperStructure overhead.
   */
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

  /**
   * Dynamic auto routine using on-the-fly path generation (`DriveToPose`) instead of pre-computed
   * Choreo paths. Sequence: Intake -> Drive to Branch -> Score (or Descore).
   */
  public static Command repulsorAuto(Drive drive, CoralCycle... cycles) {
    int i = 0;
    SequentialCommandGroup out = new SequentialCommandGroup();
    out.addCommands(Commands.runOnce(() -> intakeRequest = false));
    for (CoralCycle cycle : cycles) {
      // Skip high/low specific descore enums in the loop logic
      if (cycle.level == ScoringLevel.DESCORE_ALG_HIGH
          || cycle.level == ScoringLevel.DESCORE_ALG_LOW) continue;

      Logger.recordOutput(
          "RepulsorAutos/Auto Branch " + i, getBranchScoringPosition(cycle.branch()));
      Logger.recordOutput(
          "RepulsorAutos/Auto Intake Location " + i, getIntakingPosition(cycle.intakeLoc()));

      // Add Intake step
      if (cycle.intakeLoc() != IntakeLocation.PRELOAD && cycle.intakeLoc != IntakeLocation.NONE) {
        out.addCommands(intakeAndDrive(drive, cycle));
      }

      // Add Score/Descore step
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

  /**
   * Drives to intake location while running intake. Uses a ParallelDeadline to run the intake UNTIL
   * the drive is close to the target. Slows down (intakeDriveSpeed) when approaching the station.
   */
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

  /**
   * Drives to scoring position and executes a wiggle/push motion to ensure latching. 1. Drive to
   * pose 2. Wait for arm to be ready (INTERMEDIATE_SCORE_CORAL) 3. Wiggle forward (0.4 speed) and
   * back (-0.2 speed) repeatedly until SCORED.
   */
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

  // Overload for specific Repulsor usage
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
                    // Back up quickly to rip algae off
                    DriveCommands.robotRelativeDrive(drive, () -> 0, () -> -0.6, () -> 0)
                        .withTimeout(1)
                        .andThen(finishDescore())));
  }

  // Helper to determine if we are descoring high or low algae based on branch index
  private static ScoringLevel descoreLocation(CoralCycle cycle) {
    return (cycle.level.getValue() / 2) % 2 == 0
        ? ScoringLevel.DESCORE_ALG_HIGH
        : ScoringLevel.DESCORE_ALG_LOW;
  }
}

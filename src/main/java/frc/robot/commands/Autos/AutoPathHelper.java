package frc.robot.commands.Autos;

import choreo.Choreo;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.FieldConstants.CoralStation;
import frc.robot.FieldConstants.StagingPositions;
import frc.robot.SuperStructure;
import frc.robot.SuperStructure.SuperStructureState;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.AllianceFlipUtil;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class AutoPathHelper {
  private static AutoFactory autoFactory;
  private static SuperStructure ss;

  private static boolean intakeRequest;
  private static boolean prepCoralRequest;
  private static boolean scoreCoralRequest;
  private static ScoringLevel scoringLevel = ScoringLevel.LEVEL_4;

  public record CoralCycle(BranchLocation branch, ScoringLevel level, IntakeLocation intakeLoc) {}

  public enum ScoringLevel {
    LEVEL_1(1),
    LEVEL_2(2),
    LEVEL_3(3),
    LEVEL_4(4);

    private final int value;

    ScoringLevel(int value) {
      this.value = value;
    }

    public int getValue() {
      return value;
    }
  }

  public enum BranchLocation {
    A(1),
    B(0),
    C(11),
    D(10),
    E(9),
    F(8),
    G(7),
    H(6),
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
  }

  public enum IntakeLocation {
    ICE_CREAM_LEFT(
        StagingPositions.leftIceCream.transformBy(new Transform2d(0, 0, new Rotation2d(Math.PI)))),
    ICE_CREAM_MIDDLE(
        StagingPositions.middleIceCream.transformBy(
            new Transform2d(0, 0, new Rotation2d(Math.PI)))),
    ICE_CREAM_RIGHT(
        StagingPositions.rightIceCream.transformBy(new Transform2d(0, 0, new Rotation2d(Math.PI)))),
    CORAL_STATION_LEFT(CoralStation.leftStationScoringPosition),
    CORAL_STATION_RIGHT(CoralStation.rightStationScoringPosition),
    PRELOAD(new Pose2d());

    private final Pose2d position;

    IntakeLocation(Pose2d position) {
      this.position = position;
    }

    public Pose2d getPosition() {
      return position;
    }
  }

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

  public static int getScoringLevel() {
    return scoringLevel.getValue();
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

  private static int getBranchIndex(BranchLocation branch) {
    if (DriverStation.getAlliance().isEmpty()) return 0;
    int allianceFactor = DriverStation.getAlliance().get() == Alliance.Red ? 12 : 0;
    return branch.getValue() + allianceFactor;
  }

  public static void logBranchFromEnum(BranchLocation branch) {
    int index = getBranchIndex(branch);
    Logger.recordOutput(
        "Auto current branch", Drive.getBranchScoreLocations().toArray(new Pose2d[0])[index]);
  }

  private static Pose2d getIntakeLocation(IntakeLocation loc) {
    return AllianceFlipUtil.applyRotational(loc.getPosition());
  }

  public static void logIntakeLocation(IntakeLocation loc) {
    Logger.recordOutput("Auto current intake location", getIntakeLocation(loc));
  }

  public static Command repulsorAutoDriveOnly(Drive swerve, CoralCycle... cycles) {
    return Commands.defer(
        () -> {
          int i = 0;
          Command out = new WaitCommand(0);
          for (CoralCycle cycle : cycles) {
            Logger.recordOutput(
                "RepulsorAutos/Auto branch " + i, branchIndexToPose(getBranchIndex(cycle.branch)));
            Logger.recordOutput(
                "RepulsorAutos/Auto intake location " + i, getIntakeLocation(cycle.intakeLoc));
            if (cycle.intakeLoc != IntakeLocation.PRELOAD) {
              out =
                  out.andThen(
                      new DriveToPose(
                          swerve, () -> getIntakeLocation(cycle.intakeLoc), () -> true));
            }
            out =
                out.andThen(
                    smartDriveToArbitraryBranch(swerve, () -> getBranchIndex(cycle.branch)));
            i++;
          }
          return out;
        },
        Set.of());
  }

  private static Command smartDriveToArbitraryBranch(Drive swerve, Supplier<Integer> index) {
    return new DriveToPose(swerve, () -> branchIndexToPose(index.get()), () -> true);
  }

  private static Pose2d branchIndexToPose(int index) {
    return Drive.getBranchScoreLocations().get(index);
  }
}

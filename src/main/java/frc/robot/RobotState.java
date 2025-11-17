package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.Constants.CoralConstants;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.SuperStructure.ScoringPosition;
import frc.robot.SuperStructure.SuperStructureState;
import java.util.Map;
import java.util.Optional;
import java.util.TreeMap;
import lombok.Getter;
import lombok.Setter;

public class RobotState {

  public record ArmStrafeState(double armAngleRad, double strafeDistanceMeters) {}

  @Getter @Setter private ScoringPosition lockedScoringPosition;

  @Getter @Setter private boolean visionTargetSeen = false;
  @Getter @Setter private boolean alignedForAutonomous = false;

  /* No vision odometry */
  @Getter @Setter private Pose2d blindOdometryPose = new Pose2d();

  /* Yes vision odometry */
  @Getter @Setter private Pose2d estimatedPose = new Pose2d();
  @Getter @Setter private Twist2d robotVelocity = new Twist2d();

  // Superstructure
  @Getter @Setter private double elevatorHeightMeters = 0;
  @Getter @Setter private double strafePosMeters = 0;

  @Getter @Setter private double armAngleRads = 0;
  @Getter @Setter private double hangAngleRads = 0;

  @Getter @Setter private double centerGravityHeightMeters;

  @Getter @Setter private boolean coralAvailable = false;

  @Getter @Setter private boolean algaeAvailable = false;

  // Ground Intake
  @Getter @Setter private double groundIntakeRads = 0;
  @Getter @Setter private double groundIntakeRollerRadsPerSec = 0;
  @Getter @Setter private double coralFeederRollerRadsPerSec = 0;
  @Getter @Setter private double coralIntakeRollerRadsPerSec = 0;
  @Getter @Setter private boolean mickeyLimitSwitch = false;

  @Getter @Setter private boolean elevatorHasHomed = false;
  @Getter @Setter private boolean strafeHasHomed = false;
  // Superstructure Setpoints
  @Getter @Setter private double elevatorSetpointMeters = 0;
  @Getter @Setter private double strafeSetpointMeters = 0;
  @Getter @Setter private double armSetpointRadians = 0;
  @Getter @Setter private double groundIntakeSetpointRadians = 0;
  @Getter @Setter private SuperStructureState superStructureState = SuperStructureState.IDLE;

  // Drive Setpoints
  @Getter @Setter private Pose2d leftBranchPose = new Pose2d();
  @Getter @Setter private Pose2d rightBranchPose = new Pose2d();
  @Getter @Setter private Pose2d facePose = new Pose2d();

  @Getter @Setter private boolean atBranchPose = false;
  @Getter @Setter private boolean readyToAutoScore = false;
  @Getter @Setter private boolean readyToPrep = false;

  private static RobotState instance;

  private RobotState() {}

  public static RobotState getInstance() {
    if (instance == null) instance = new RobotState();
    return instance;
  }

  /* Field Velocity from robot velocity */
  public Twist2d fieldVelocity() {
    Translation2d linearFieldVelocity =
        new Translation2d(robotVelocity.dx, robotVelocity.dy).rotateBy(estimatedPose.getRotation());
    return new Twist2d(
        linearFieldVelocity.getX(), linearFieldVelocity.getY(), robotVelocity.dtheta);
  }

  public void setClawState(boolean clawState) {}

  public static double metersToRotationsElevator(double meters, double drumRadiusMeters) {
    return meters / (2 * Math.PI * drumRadiusMeters);
  }

  public static double rotationsToMetersElevator(double rotations, double drumRadiusMeters) {
    return rotations * (2 * Math.PI * drumRadiusMeters);
  }

  /*
   * Converts from WPILIB robot coordinate system setpoint to a strafe setpoint in meters
   * Ex. having the strafe be centered relative to robot center requires it to be
   * at LATERATOR_TO_CENTER_OF_ROBOT.getX() in meters
   *
   * @return Converts a robot relative x position(where x+ goess to the intake and x- goes towards the elevator) into position of strafe inside strafe's coordinate system
   * (where strafe's internal coordinate system increases as the x position decreases)
   */
  public static double robotRelativeToStrafeMeters(double robotRelativeMeters) {
    return -robotRelativeMeters + Constants.CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getX();
  }

  /*
   * Converts from strafe coordinate system to a robot relative system
   * Mostly useful for logging laterator pose using the current strafe position
   *
   * @return Robot relative coordinate of the strafe in meters
   */
  public static double strafeMetersToRobotRelative(double strafeMeters) {
    return -(strafeMeters - Constants.CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getX());
  }

  /**
   * IF I WANTED TO ROUND 0.056 SECONDS TO THE NEAREST 0.02 SECONDS (ROBOT LOOP TIME), VALUE TO
   * ROUND = 0.056, INCREMENT TO ROUND TO = 0.02, ROUNDS TO 0.06
   *
   * @param valueToRound
   * @param incrementToRoundTo
   * @return
   */
  public static double roundToNearest(double valueToRound, double incrementToRoundTo) {
    return Math.round(valueToRound / incrementToRoundTo) * incrementToRoundTo;
  }

  public static double roundToNearestHundredth(double value) {
    return roundToNearest(value, 0.01);
  }

  /**
   * Inverse kinematics for the arm
   *
   * @param translation3d pose of the end effector relative to the robot center. Strafe(the x
   *     coordinate, doesn't do anything)
   * @return [strafeHeight, elevatorHeight, armAngle]
   */
  public static Optional<double[]> coralInverseKinematics(Translation3d pose) {

    /* coordinates from arm base to end effector, still in the WPILIB coordinate system */
    double effectiveY = pose.getY() - CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getY();
    double effectiveZ = pose.getZ() - CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getZ();
    double armZ = Math.sqrt(Math.pow(CoralArmConstants.ARM_LENGTH, 2) - Math.pow(effectiveY, 2));
    double angle = Math.atan2(armZ, effectiveY);

    angle = Units.degreesToRadians(180) - angle;

    double elevatorZ;
    if (effectiveZ - armZ < 0) {
      angle = -angle;
      armZ = -armZ;
    }
    elevatorZ = effectiveZ - armZ;
    if (angle < CoralArmConstants.MIN_ANGLE
        || angle > CoralArmConstants.MAX_ANGLE
        || elevatorZ < 0
        || elevatorZ > ElevatorConstants.SOFT_LIMIT_HEIGHT) {
      @SuppressWarnings("resource")
      Alert alert = new Alert("Coral Inverse Kinematics out of bounds", AlertType.kWarning);
      alert.set(true);

      return Optional.empty();
    }
    return Optional.of(new double[] {elevatorZ, angle});
  }

  // Pose3d Relative to the robotCenter. Strafe pose(the x coordinate) still needs to be applied
  // with a transform.
  public static Pose3d coralForwardKinematics(double elevatorHeight, double armAngle) {
    double y = -CoralArmConstants.ARM_LENGTH * Math.cos(armAngle);
    double z = CoralArmConstants.ARM_LENGTH * Math.sin(armAngle);
    return new Pose3d(
        new Translation3d(
            0,
            y + CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getY(),
            CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getZ() + elevatorHeight + z),
        new Rotation3d());
  }

  public static Pose3d coralEndEffectorPose() {
    return coralForwardKinematics(
        RobotState.getInstance().getElevatorHeightMeters(),
        RobotState.getInstance().getArmAngleRads());
  }

  public static TreeMap<Double, Translation3d> coralScoreTranslations(
      Translation3d start, Translation3d end, double total_time) {
    double dy = end.getY() - start.getY();
    double dz = end.getZ() - start.getZ();
    // map timestamp to translation3d's.

    // splits total time into steps -> 20ms per step
    double time_per_step = 0.02;
    double steps = total_time / time_per_step; // number of steps
    TreeMap<Double, Translation3d> path = new TreeMap<>();
    for (int i = 0; i <= steps; i++) {
      double current_time = i * time_per_step;
      double t = i / steps; // percentage of the way through the path
      path.put(current_time, new Translation3d(0, start.getY() + dy * t, start.getZ() + dz * t));
    }
    return path;
  }

  public static TreeMap<Double, Optional<double[]>> coralScorePoses(
      Translation3d start, Translation3d end, double total_time) {
    TreeMap<Double, Translation3d> path = coralScoreTranslations(start, end, total_time);
    TreeMap<Double, Optional<double[]>> pose = new TreeMap<>();
    double[][] startAngles = new double[path.size()][3];
    int i = 0;
    for (Map.Entry<Double, Translation3d> entry : path.entrySet()) {
      Optional<double[]> angles = coralInverseKinematics(entry.getValue());
      pose.put(entry.getKey(), angles);
      if (!angles.isEmpty()) {
        startAngles[i] = angles.get();
      }
      i++;
    }
    // Logger.recordOutput("Coral Inverse Kinematics/Robot Setpoints", startAngles);
    // Logger.recordOutput(
    //     "Coral Inverse Kinematics/Calculated Setpoints",
    //     path.values().stream()
    //         .map(x -> new Translation2d(x.getY(), x.getZ()))
    //         .toArray(Translation2d[]::new));
    return pose;
  }

  public static TreeMap<Double, Optional<double[]>> coralScorePoses(
      double armAngleStart,
      double elevatorHeightStart,
      double armAngleEnd,
      double elevatorHeightEnd,
      double total_time) {
    return coralScorePoses(
        coralForwardKinematics(elevatorHeightStart, armAngleStart).getTranslation(),
        coralForwardKinematics(elevatorHeightEnd, armAngleEnd).getTranslation(),
        total_time);
  }

  public static TreeMap<Double, Optional<double[]>> coralScorePoses(
      double armAngleStart,
      double elevatorHeightStart,
      double armAngleEnd,
      double elevatorHeightEnd) {
    return coralScorePoses(armAngleStart, elevatorHeightStart, armAngleEnd, elevatorHeightEnd, 0.7);
  }

  public static TreeMap<Double, Optional<double[]>> coralScorePoses(
      Translation3d start, Translation3d end) {
    return coralScorePoses(start, end, 0.7);
  }

  public static boolean getInstance(Object object) {
    // TODO Auto-generated method stub
    throw new UnsupportedOperationException("Unimplemented method 'getInstance'");
  }
}

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import java.util.TreeMap;
import lombok.Getter;
import lombok.Setter;

public class RobotState {

  public record ArmStrafeState(double armAngleRad, double strafeDistanceMeters) {}

  @Getter @Setter private boolean visionTargetSeen = false;
  @Getter @Setter private boolean alignedForAutonomous = false;

  /* No vision odometry */
  @Getter @Setter private Pose2d blindOdometryPose = new Pose2d();

  /* Yes vision odometry */
  @Getter @Setter private Pose2d estimatedPose = new Pose2d();
  @Getter @Setter private Twist2d robotVelocity = new Twist2d();

  @Getter @Setter private double centerGravityHeightMeters;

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

  // Pose3d Relative to the robotCenter. Strafe pose(the x coordinate) still needs to be applied
  // with a transform.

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
}

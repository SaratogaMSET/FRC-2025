package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants.CoralArmConstants;

public class RobotState {

  /* No vision odometry */
  private Pose2d odometryPose = new Pose2d();

  /* Yes vision odometry */
  private Pose2d estimatedPose = new Pose2d();
  private Rotation2d lastGyroAngle = new Rotation2d();
  private Twist2d robotVelocity = new Twist2d();
  private double elevatorPositionMeters = 0;

  // Superstructure
  private double elevatorHeightMeters = 0;
  private double strafePosMeters = 0;
  private double armAngleRads = 0;
  private boolean clawState = true;

  /** Dependent on Arm Subsystem Piston (Closed --> Coral, Open --> No Coral) */
  private boolean hasCoral = false;

  private boolean hasAlgae = false;

  // Ground Intake
  private double groundIntakeRads = 0;
  private double groundIntakeRollerRadsPerSecond = 0;
  private double coralFeederRollerRadsPerSecond = 0;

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

  /* Pure odometry information without vision. Only used for SIM */
  public Pose2d getBlindOdometryPose() {
    return odometryPose;
  }

  /* Pure odometry information without vision. */
  public void setBlindOdometryPose(Pose2d odometryPose) {
    this.odometryPose = odometryPose;
  }

  public Pose2d getEstimatedPose() {
    return estimatedPose;
  }

  public Twist2d getRobotVelocity() {
    return robotVelocity;
  }

  public void setEstimatedPose(Pose2d newPose) {
    this.estimatedPose = newPose;
  }

  public void setRobotVelocity(Twist2d robotVelocity) {
    this.robotVelocity = robotVelocity;
  }

  // Getters and Setters for the specified fields
  public double getElevatorHeightMeters() {
    return elevatorHeightMeters;
  }

  public void setElevatorHeightMeters(double elevatorHeightMeters) {
    this.elevatorHeightMeters = elevatorHeightMeters;
  }

  public double getStrafePosMeters() {
    return strafePosMeters;
  }

  public void setStrafePosMeters(double strafePosMeters) {
    this.strafePosMeters = strafePosMeters;
  }

  public double getArmAngleRads() {
    return armAngleRads;
  }

  public void setArmAngleRads(double armAngleRads) {
    this.armAngleRads = armAngleRads;
  }

  public double getGroundIntakeRads() {
    return groundIntakeRads;
  }

  public void setGroundIntakeRads(double groundIntakeRads) {
    this.groundIntakeRads = groundIntakeRads;
  }

  /**
   * Dependent on Arm Subsystem Piston (Closed --> Coral, Open --> No Coral)
   *
   * <p>Open = True, Closed = False
   */
  public boolean hasCoral() {
    return hasCoral;
  }

  public void setCoralState(boolean hasCoral) {
    this.hasCoral = hasCoral;
  }

  public boolean hasAlgae() {
    return hasAlgae;
  }

  public void setAlgaeState(boolean hasAlgae) {
    this.hasAlgae = hasAlgae;
  }

  /* TODO: Update this */
  public double centerGravityHeightMeters() {
    return Units.inchesToMeters(10);
  }

  public double getGroundIntakeRollerRadsPerSec() {
    return groundIntakeRollerRadsPerSecond;
  }

  public void setGroundIntakeRollerRadsPerSec(double groundIntakeRollerRadsPerSecond) {
    this.groundIntakeRollerRadsPerSecond = groundIntakeRollerRadsPerSecond;
  }

  public double getCoralFeederRollerRadsPerSecond() {
    return coralFeederRollerRadsPerSecond;
  }

  public void setCoralFeederRollerRadsPerSecond(double coralFeederRollerRadsPerSecond) {
    this.coralFeederRollerRadsPerSecond = coralFeederRollerRadsPerSecond;
  }

  public void setClawState(boolean clawState) {}

  public static double metersToRotationsElevator(double meters, double drumRadiusMeters) {
    return meters / (2 * Math.PI * drumRadiusMeters);
  }

  public static double rotationsToMetersElevator(double rotations, double drumRadiusMeters) {
    return rotations * (2 * Math.PI * drumRadiusMeters);
  }
  /**
   * Inverse kinematics for the arm
   *
   * @param translation3d pose of the end effector (negative x is towards the reef, positive x is
   *     inside the robot)
   * @return [strafeHeight, elevatorHeight, armAngle]
   */
  public static double[] coralInverseKinematics(Translation3d pose) {
    double armZ = Math.sqrt(Math.pow(CoralArmConstants.ARM_LENGTH, 2) - Math.pow(pose.getX(), 2));
    double angle = Math.atan2(armZ, pose.getX());
    double elevatorZ;
    if (pose.getZ() - armZ < 0) {
      angle = -angle;
      armZ = -armZ;
    }
    elevatorZ = pose.getZ() - armZ;
    return new double[] {pose.getY(), elevatorZ, angle};
  }
}

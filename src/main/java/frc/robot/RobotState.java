package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.Constants.CoralConstants;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;
import frc.robot.Constants.ElevatorConstants;
import java.util.Map;
import java.util.Optional;
import java.util.TreeMap;
import org.littletonrobotics.junction.Logger;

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
   * @param translation3d pose of the end effector relative to the robot center.
   * @return [strafeHeight, elevatorHeight, armAngle]
   */
  public static Optional<double[]> coralInverseKinematics(Translation3d pose) {

    /* coordinates from arm base to end effector, still in the WPILIB coordinate system */
    double effectiveX = pose.getX() - CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getX();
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
        || elevatorZ > ElevatorConstants.SOFT_LIMIT_HEIGHT
        || effectiveX < CoralStrafeConstants.MIN_HEIGHT
        || effectiveX > CoralStrafeConstants.MAX_HEIGHT) {
      Alert alert = new Alert("Coral Inverse Kinematics out of bounds", AlertType.kWarning);
      alert.set(true);
      Logger.recordOutput("Skibidi/Toilet", new double[] {effectiveX, elevatorZ, angle});

      return Optional.empty();
    }
    return Optional.of(new double[] {effectiveX, elevatorZ, angle});
  }

  // Pose3d Relative to the robotCenter
  public static Pose3d coralForwardKinematics(
      double strafeHeight, double elevatorHeight, double armAngle) {
    double y = -CoralArmConstants.ARM_LENGTH * Math.cos(armAngle);
    double z = CoralArmConstants.ARM_LENGTH * Math.sin(armAngle);
    return new Pose3d(
        new Translation3d(
            strafeHeight + CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getX(),
            y + CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getY(),
            CoralConstants.LATERATOR_TO_CENTER_OF_ROBOT.getZ() + elevatorHeight + z),
        new Rotation3d());
  }

  public static Pose3d coralEndEffectorPose() {
    return coralForwardKinematics(
        RobotState.getInstance().getStrafePosMeters(),
        RobotState.getInstance().getElevatorHeightMeters(),
        RobotState.getInstance().getArmAngleRads());
  }

  public static TreeMap<Double, Translation3d> coralScoreTranslations(
      Translation3d start, Translation3d end) {
    double dx = end.getX() - start.getX();
    double dy = end.getY() - start.getY();
    double dz = end.getZ() - start.getZ();
    // map timestamp to translation3d's.
    // total time: 0.3s -> 20ms per step
    double time_per_step = 0.02;
    double steps = 0.3 / time_per_step; // number of steps
    TreeMap<Double, Translation3d> path = new TreeMap<>();
    for (int i = 0; i < steps; i++) {
      double current_time = i * time_per_step;
      double t = i / steps; // percentage of the way through the path
      path.put(
          current_time,
          new Translation3d(start.getX() + dx * t, start.getY() + dy * t, start.getZ() + dz * t));
    }
    return path;
  }

  public static TreeMap<Double, Optional<double[]>> coralScorePoses(
      Translation3d start, Translation3d end) {
    TreeMap<Double, Translation3d> path = coralScoreTranslations(start, end);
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
    Logger.recordOutput("Coral Inverse Kinematics/Robot Setpoints", startAngles);
    Logger.recordOutput(
        "Coral Inverse Kinematics/Calculated Setpoints",
        path.values().stream()
            .map(x -> new Translation2d(x.getY(), x.getZ()))
            .toArray(Translation2d[]::new));
    return pose;
  }
}

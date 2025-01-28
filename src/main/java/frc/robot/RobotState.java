package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
// import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;

public class RobotState {

  /* Pose Estimation */
  // private Pose2d odometryPose = new Pose2d();
  private Pose2d estimatedPose = new Pose2d();
  // private Rotation2d lastGyroAngle = new Rotation2d();
  private Twist2d robotVelocity = new Twist2d();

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
}

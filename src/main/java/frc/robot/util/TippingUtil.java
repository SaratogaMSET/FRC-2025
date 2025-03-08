package frc.robot.util;

import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.Drive;

public class TippingUtil {
  /*In M/S^2 */
  public static double maxAccelWithoutTipping() {
    double centerOfGravityX = Drive.DRIVE_WIDTH / 2;
    double centerOfGravityY = RobotState.getInstance().getCenterGravityHeightMeters();
    double gravityAccel = Constants.GRAVITY;
    double scaleFactor = gravityAccel / centerOfGravityY;
    double maxInertia = centerOfGravityX * scaleFactor;
    return maxInertia;
  }
}

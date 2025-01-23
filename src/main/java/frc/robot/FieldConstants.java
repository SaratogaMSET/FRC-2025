package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Filesystem;
import org.littletonrobotics.junction.Logger;

/**
 * Contains various field dimensions and useful reference points. Dimensions are in meters, and sets
 * of corners start in the lower left moving clockwise. <b>All units in Meters</b> <br>
 * <br>
 *
 * <p>All translations and poses are stored with the origin at the rightmost point on the BLUE
 * ALLIANCE wall.<br>
 * <br>
 * Length refers to the <i>x</i> direction (as described by wpilib) <br>
 * Width refers to the <i>y</i> direction (as described by wpilib)
 */
public class FieldConstants {
  public static double aprilTagWidth = Units.inchesToMeters(6.50);
  public static AprilTagFieldLayout aprilTags;

  public static double ALGAE_DIAMETER_METERS = Units.inchesToMeters(16.25); 

  static {
    try {
      aprilTags =
          new AprilTagFieldLayout(
              Filesystem.getDeployDirectory().toPath().resolve("2024-crescendo.json"));
      Logger.recordOutput("Loaded in the custom AprilTag map", true);
    } catch (Exception e) {
      Logger.recordOutput("Failed to load custom tag map, loading the normal version", false);
      aprilTags = AprilTagFields.k2024Crescendo.loadAprilTagLayoutField();
    }
  }
}

package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Filesystem;
import org.littletonrobotics.junction.Logger;

public class FieldConstants {
  public static final class Barge {
    // innaccurate values
    public static final Translation3d blueBarge =
        new Translation3d(
            Units.inchesToMeters(321.5),
            Units.inchesToMeters(224.4375),
            Units.inchesToMeters(88.01));
    public static final Translation3d redBarge =
        new Translation3d(
            Units.inchesToMeters(321.5),
            Units.inchesToMeters(224.4375),
            Units.inchesToMeters(88.01));
  }

  public static double aprilTagWidth = Units.inchesToMeters(6.50);
  public static AprilTagFieldLayout aprilTags;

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

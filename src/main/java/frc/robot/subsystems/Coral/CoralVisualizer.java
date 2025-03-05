package frc.robot.subsystems.Coral;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.FieldConstants;
import frc.robot.util.AllianceFlipUtil;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.Supplier;
import java.util.stream.Stream;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;

public class CoralVisualizer {
  @Setter private static Supplier<Pose2d> robotPoseSupplier = Pose2d::new;
  @Setter private static Supplier<Double> elevatorHeightSupplier = () -> 0.0;
  @Setter private static Supplier<Double> strafePositionSupplier = () -> 0.0;
  @Setter private static Supplier<Rotation2d> armAngleSupplier = Rotation2d::new;
  @Setter private static Supplier<Rotation2d> groundIntakeSupplier = Rotation2d::new;

  private static final List<Translation2d> autoCoral = new ArrayList<>();

  private static boolean hasCoral = false;
  private static boolean inFeeder = false;

  public static void clearCoral() {
    autoCoral.clear();
  }

  public static void showAutoCoral() {
    if (autoCoral.isEmpty()) {
      Logger.recordOutput("CoralVisualizer/StagedCoral", new Pose3d[] {});
    }
    // Show auto coral
    Stream<Translation2d> presentCoral = autoCoral.stream().filter(Objects::nonNull);
    Logger.recordOutput(
        "CoralVisualizer/StagedCoral",
        presentCoral
            .map(
                translation ->
                    new Pose3d(
                        translation.getX(),
                        translation.getY(),
                        Units.inchesToMeters(5.9375),
                        new Rotation3d(0, Units.degreesToRadians(90), 0)))
            .toArray(Pose3d[]::new)); // 3d Poses for Visualization on 3d Field
  }

  public static void resetAutoCoral() {
    autoCoral.clear();
    autoCoral.add(
        AllianceFlipUtil.apply(FieldConstants.StagingPositions.leftIceCream.getTranslation()));
    autoCoral.add(
        AllianceFlipUtil.apply(FieldConstants.StagingPositions.middleIceCream.getTranslation()));
    autoCoral.add(
        AllianceFlipUtil.apply(FieldConstants.StagingPositions.rightIceCream.getTranslation()));
  }

  public static void takeAutoCoral(int coral) {
    autoCoral.set(coral, null);
    hasCoral = true;
    inFeeder = true;
  }

  public static void takeAutoCoral() {
    for (int i = 0; i < autoCoral.size(); i++) {
      /* within 0.4 meters TODO: Find final acceptable tolerance for coral simulation */
      if (autoCoral.get(i) != null
          && autoCoral.get(i).getDistance(robotPoseSupplier.get().getTranslation()) < 0.4) {
        takeAutoCoral(i);
        hasCoral = true;
        inFeeder = true;
        break;
      }
    }
  }

  public static void showHeldCoral() {
    Logger.recordOutput("CoralVisualizer/HasCoral", hasCoral);
    if (hasCoral && inFeeder) {
      Logger.recordOutput("CoralVisualizer/HeldCoral", new Pose3d[] {getFeederPose3d()});
    } else if (hasCoral) {
      Logger.recordOutput("CoralVisualizer/HeldCoral", new Pose3d[] {getArmPose3d()});
    } else {
      Logger.recordOutput("CoralVisualizer/HeldCoral", new Pose3d[] {});
    }
  }

  public static void dropCoral() {
    hasCoral = false;
    inFeeder = false;
  }

  public static void moveToArm() {
    inFeeder = false;
  }

  public static Pose3d getEndEffectorPose3d() {
    Rotation2d armAngle = armAngleSupplier.get();
    double x = CoralArmConstants.ARM_LENGTH * Math.cos(armAngle.getRadians());
    double z = CoralArmConstants.ARM_LENGTH * Math.sin(armAngle.getRadians());
    return new Pose3d(
        new Translation3d(x, strafePositionSupplier.get(), elevatorHeightSupplier.get() + z),
        new Rotation3d());
  }

  public static Pose3d getArmPose3d() {
    Rotation2d armAngle = armAngleSupplier.get();
    double x = CoralArmConstants.ARM_LENGTH * Math.cos(armAngle.getRadians());
    double y = CoralArmConstants.ARM_LENGTH * Math.sin(armAngle.getRadians());
    return new Pose3d(
        new Translation3d(
            robotPoseSupplier.get().getTranslation().getX() + x,
            robotPoseSupplier.get().getTranslation().getY() + strafePositionSupplier.get(),
            elevatorHeightSupplier.get() + 0.7 + y),
        new Rotation3d(0, Units.degreesToRadians(135), 0));
  }

  public static Pose3d getFeederPose3d() {
    return new Pose3d(
        new Translation3d(
            robotPoseSupplier.get().getTranslation().getX(),
            robotPoseSupplier.get().getTranslation().getY(),
            0),
        new Rotation3d());
  }
}

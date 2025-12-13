package frc.robot.subsystems.Vision;

import static frc.robot.subsystems.Vision.VisionConstants.angularStdDevBaseline;
import static frc.robot.subsystems.Vision.VisionConstants.angularStdDevMegatag2Factor;
import static frc.robot.subsystems.Vision.VisionConstants.cameraStdDevFactors;
import static frc.robot.subsystems.Vision.VisionConstants.linearStdDevBaseline;
import static frc.robot.subsystems.Vision.VisionConstants.linearStdDevMegatag2Factor;
import static frc.robot.subsystems.Vision.VisionConstants.maxAmbiguity;
import static frc.robot.subsystems.Vision.VisionConstants.maxZError;
import static frc.robot.subsystems.Vision.VisionConstants.robotToCameraChum;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.FieldConstants;
import frc.robot.RobotState;
import frc.robot.subsystems.Vision.VisionIO.PoseObservationType;
import frc.robot.util.EqualsUtil;
import java.util.LinkedList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class Vision2 extends SubsystemBase {
  private final VisionConsumer consumer;
  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private final Alert[] disconnectedAlerts;

  public Vision2(VisionConsumer consumer, VisionIO... io) {
    Logger.recordOutput("Vision2/summary/coralPose", new Pose3d());
    this.io = io;
    this.consumer = consumer;
    this.inputs = new VisionIOInputsAutoLogged[io.length];
    for (int i = 0; i < inputs.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }
    this.disconnectedAlerts = new Alert[io.length];
    for (int i = 0; i < inputs.length; i++) {
      disconnectedAlerts[i] =
          new Alert(
              "Vision camera " + Integer.toString(i) + " is disconnected.",
              Alert.AlertType.kWarning);
    }
  }

  public Rotation2d getTargetX(int cameraId) {
    return inputs[cameraId].latestTargetObservation.tx();
  }

  // CameraId is 1 for chum
  public Optional<Translation2d> chumToCoral() {
    double tx = inputs[1].latestCoralObservation.tx().getRadians();
    double ty = inputs[1].latestCoralObservation.ty().getRadians();
    double camera_height = robotToCameraChum.getZ();

    double height;
    if (ty < 0) { // Coral is vertical (standing upright)
      height = FieldConstants.Coral.length / 2 - camera_height;

    } else { // Coral is horinzontal (lying down)
      height = camera_height - FieldConstants.Coral.diameter / 2;
    }
    double distance = height / Math.tan(-ty);
    Translation2d camToCoral = new Translation2d(distance * Math.cos(-tx), distance * Math.sin(-tx));
    Logger.recordOutput("Vision2/CamToCoral", camToCoral);
    if (tx == 0 && ty == 0) {
      return Optional.empty();
    }
    return Optional.ofNullable(
        robotToCameraChum.getTranslation().toTranslation2d().plus(camToCoral));
  }

  public Optional<Pose3d> coralPose3d() {
    double ty = inputs[1].latestCoralObservation.ty().getRadians();
    double tx = inputs[1].latestCoralObservation.tx().getRadians();
    double coral_height;
    if (ty > 0) {
      coral_height = FieldConstants.Coral.length / 2;

    } else {
      coral_height = FieldConstants.Coral.diameter / 2;
    }
    if (tx == 0 && ty == 0) {
      return Optional.empty();
    }
    return Optional.ofNullable(
        new Pose3d(
                RobotState.getInstance()
                    .getEstimatedPose()
                    .plus(new Transform2d(chumToCoral().get(), new Rotation2d())))
            .plus(new Transform3d(0, 0, coral_height, new Rotation3d())));
  }

  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }

  @Override
  public void periodic() {
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
    }

    List<Pose3d> allTagPoses = new LinkedList<>();
    List<Pose3d> allRobotPoses = new LinkedList<>();
    List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
    List<Pose3d> allRobotPosesRejected = new LinkedList<>();

    for (int cameraId = 0; cameraId < io.length; cameraId++) {
      disconnectedAlerts[cameraId].set(!inputs[cameraId].connected);
      List<Pose3d> tagPoses = new LinkedList<>();
      List<Pose3d> robotPoses = new LinkedList<>();
      List<Pose3d> robotPosesAccepted = new LinkedList<>();
      List<Pose3d> robotPosesRejected = new LinkedList<>();
      for (int id : inputs[cameraId].tagIds) {
        var tagPose = FieldConstants.aprilTags.getTagPose(id);
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
        }
      }
      for (var observation : inputs[cameraId].poseObservations) {
        // low ambuguity is one
        // the pose should prob be on the field and on the ground
        // trig solve doesnt work at long distances

        boolean rejectPose =
            observation.tagCount() == 0
                // check whether ambiguity is too high (only for single tag as the saved ambiguity
                // is for the first tag)
                || (observation.tagCount() == 1 && observation.ambiguity() > maxAmbiguity)
                // make sure the robot is on the ground and within reasonable z error
                || observation.pose().getZ() > maxZError
                || (Math.abs(observation.averageTagDistance()) > 3.75
                    && observation.type() == PoseObservationType.MEGATAG_2
                    && observation.tagCount() == 1)
                || (observation.tagCount() == 1
                    && !EqualsUtil.epsilonEquals(
                        observation.pose().getRotation().getX(), 0, Units.degreesToRadians(7.5)))
                || (observation.tagCount() == 1
                    && !EqualsUtil.epsilonEquals(
                        observation.pose().getRotation().getY(), 0, Units.degreesToRadians(7.5)))
                // check if pose is within field boundaries
                || observation.pose().getX() < 0.0
                || observation.pose().getX() > FieldConstants.aprilTags.getFieldLength()
                || observation.pose().getY() < 0.0
                || observation.pose().getY() > FieldConstants.aprilTags.getFieldWidth();
        robotPoses.add(observation.pose());

        if (rejectPose) {
          robotPosesRejected.add(observation.pose());
          continue;
        }
        robotPosesAccepted.add(observation.pose());
        double stdDevDistanceFactor =
            Math.pow(observation.averageTagDistance(), 2.0) / observation.tagCount();
        double linearStdDev = linearStdDevBaseline * stdDevDistanceFactor;
        double angularStdDev = angularStdDevBaseline * stdDevDistanceFactor;
        // Both have no gyro influence
        if (observation.type() == PoseObservationType.MEGATAG_2) {
          linearStdDev *= linearStdDevMegatag2Factor;
          angularStdDev *= angularStdDevMegatag2Factor;
        }
        if (cameraId < cameraStdDevFactors.length) {
          linearStdDev *= cameraStdDevFactors[cameraId];
          angularStdDev *= cameraStdDevFactors[cameraId];
        }

        consumer.accept(
            observation.pose().toPose2d(),
            observation.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      }
      // Log camera datadata
      Logger.recordOutput(
          "Vision2/Camera" + Integer.toString(cameraId) + "/TagPoses",
          tagPoses.toArray(new Pose3d[tagPoses.size()]));
      Logger.recordOutput(
          "Vision2/Camera" + Integer.toString(cameraId) + "/RobotPoses",
          robotPoses.toArray(new Pose3d[robotPoses.size()]));
      Logger.recordOutput(
          "Vision2/Camera" + Integer.toString(cameraId) + "/RobotPosesAccepted",
          robotPosesAccepted.toArray(new Pose3d[robotPosesAccepted.size()]));
      Logger.recordOutput(
          "Vision2/Camera" + Integer.toString(cameraId) + "/RobotPosesRejected",
          robotPosesRejected.toArray(new Pose3d[robotPosesRejected.size()]));
      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }
    // if the calculations with tag give an acceptable robot pose, record that the tag was seen
    if (allRobotPosesAccepted.size() > 0)
      frc.robot.RobotState.getInstance().setVisionTargetSeen(true);
    else frc.robot.RobotState.getInstance().setVisionTargetSeen(false);

    Logger.recordOutput(
        "Vision2/TargetSeen", frc.robot.RobotState.getInstance().isVisionTargetSeen());

    // Log summary data
    if (coralPose3d().isPresent())
      Logger.recordOutput("Vision2/summary/coralPose", coralPose3d().get());
    Logger.recordOutput(
        "Vision2/Summary/TagPoses", allTagPoses.toArray(new Pose3d[allTagPoses.size()]));
    Logger.recordOutput(
        "Vision2/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
    Logger.recordOutput(
        "Vision2/Summary/RobotPosesAccepted",
        allRobotPosesAccepted.toArray(new Pose3d[allRobotPosesAccepted.size()]));
    Logger.recordOutput(
        "Vision2/Summary/RobotPosesRejected",
        allRobotPosesRejected.toArray(new Pose3d[allRobotPosesRejected.size()]));
  }
}

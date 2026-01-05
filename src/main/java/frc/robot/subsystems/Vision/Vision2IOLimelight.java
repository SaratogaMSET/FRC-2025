package frc.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.FieldConstants;
import frc.robot.LimelightHelpers;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Vision2IOLimelight implements VisionIO {
  private final Transform3d robotToCamera;
  private final String name;

  private final Supplier<Rotation2d> rotationSupplier;
  private final DoubleArrayPublisher orientationPublisher;

  private final DoubleSubscriber latencySubscriber;
  private final DoubleSubscriber txSubscriber;
  private final DoubleSubscriber tySubscriber;
  private final DoubleSubscriber taSubscriber;
  private final DoubleSubscriber tidSubscriber;
  private final DoubleArraySubscriber megatag1Subscriber;
  private final DoubleArraySubscriber megatag2Subscriber;

  /*
   * megatag1 and megatag2 data format:
   * 0-5 translation and rotation
   * 6 is latency
   * 7 - tag count
   * 8 - distance between tags
   * 9 average tag distance from cam
   * 10 average tag area
   * Remaining 7 (raw fiducials)
   */

  // line of best fit, making discrete continuous
  private final TimeInterpolatableBuffer<Rotation2d> headingBuffer =
      TimeInterpolatableBuffer.createBuffer(1.0);

  /**
   * Creates a new VisionIOLimelight.
   *
   * @param name The configured name of the Limelight.
   * @param rotationSupplier Supplier for the current estimated rotation, used for MegaTag 2.
   */
  public Vision2IOLimelight(
      String name, Transform3d robotToCamera, Supplier<Rotation2d> rotationSupplier) {
    this.name = name;
    if (name.equals("limelight-b")) {
      LimelightHelpers.setPipelineIndex(name, 1);
    }
    var table = NetworkTableInstance.getDefault().getTable(name);
    this.robotToCamera = robotToCamera;
    this.rotationSupplier = rotationSupplier;
    orientationPublisher = table.getDoubleArrayTopic("robot_orientation_set").publish();
    latencySubscriber = table.getDoubleTopic("tl").subscribe(0.0);
    txSubscriber = table.getDoubleTopic("tx").subscribe(0.0);
    tySubscriber = table.getDoubleTopic("ty").subscribe(0.0);
    taSubscriber = table.getDoubleTopic("ta").subscribe(0.0);
    tidSubscriber = table.getDoubleTopic("tid").subscribe(0.0);
    megatag1Subscriber = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[] {});
    megatag2Subscriber =
        table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[] {});
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.tA = taSubscriber.get();
    double entryTime = Timer.getFPGATimestamp();
    inputs.connected = (RobotController.getFPGATime() - latencySubscriber.get()) / 1000.0 < 250;
    List<PoseObservation> poseObservations = new LinkedList<>();
    Set<Integer> tagIds = new HashSet<>();
    if (name.equals("limelight-b") && LimelightHelpers.getCurrentPipelineIndex(name) == 0) {
      inputs.latestCoralObservation =
          new TargetObservation(
              Rotation2d.fromDegrees(txSubscriber.get()),
              Rotation2d.fromDegrees(tySubscriber.get()));
      inputs.latestTargetObservation = new TargetObservation(new Rotation2d(), new Rotation2d());
    } else {
      inputs.latestTargetObservation =
          new TargetObservation(
              Rotation2d.fromDegrees(txSubscriber.get()),
              Rotation2d.fromDegrees(tySubscriber.get()));
      inputs.latestCoralObservation = new TargetObservation(new Rotation2d(), new Rotation2d());
      // MegaTag pipelines
      for (var rawSample : megatag1Subscriber.readQueue()) {
        if (rawSample.value.length == 0) continue;
        for (int i = 11; i < rawSample.value.length; i += 7) {
          tagIds.add((int) rawSample.value[i]);
        }
        double timestamp = rawSample.timestamp * 1.0e-6 - rawSample.value[6] * 1.0e-3;
        double ambiguity =
            rawSample.value.length >= 18
                ? rawSample.value[17]
                : 0.0; // >= 18 means more than 2 tags
        // detected, if only 1 tag, ambiguity
        // = 0
        int tagCount = (int) rawSample.value[7];
        double averageTagDistance = rawSample.value[9];
        PoseObservationType type;
        Pose3d pose;
        var pnpTrigSolve =
            pnpTrigSolve(
                timestamp,
                averageTagDistance,
                (int) tidSubscriber.get(),
                inputs.latestTargetObservation);
        if (tagCount == 1) {
          pose = parsePose(rawSample.value);
          type = PoseObservationType.MEGATAG_1;
          poseObservations.add(
              new PoseObservation(timestamp, pose, ambiguity, tagCount, averageTagDistance, type));
        } else if (pnpTrigSolve.isPresent()) {
          pose =
              new Pose3d(
                  pnpTrigSolve(
                          timestamp,
                          averageTagDistance,
                          (int) tidSubscriber.get(),
                          inputs.latestTargetObservation)
                      .get());
          type = PoseObservationType.TRIG_SOLVE;
          poseObservations.add(
              new PoseObservation(timestamp, pose, ambiguity, tagCount, averageTagDistance, type));
        }
      }
      for (var rawSample : megatag2Subscriber.readQueue()) {
        if (rawSample.value.length == 0) continue;
        for (int i = 11; i < rawSample.value.length; i += 7) {
          tagIds.add((int) rawSample.value[i]);
        }
        poseObservations.add(
            new PoseObservation(
                // Timestamp, based on server timestamp of publish and latency
                rawSample.timestamp * 1.0e-6 - rawSample.value[6] * 1.0e-3,

                // 3D pose estimate
                parsePose(rawSample.value),

                // Ambiguity, zeroed because the pose is already disambiguated
                0.0,

                // Tag count
                (int) rawSample.value[7],

                // Average tag distance
                rawSample.value[9],

                // Observation type
                PoseObservationType.MEGATAG_2));
      }
      // Save pose observations to inputs object
      inputs.poseObservations = new PoseObservation[poseObservations.size()];
      for (int i = 0; i < poseObservations.size(); i++) {
        inputs.poseObservations[i] = poseObservations.get(i);
      }
    }
    // Save tag IDs to inputs objects
    inputs.tagIds = new int[tagIds.size()];
    int i = 0;
    for (int id : tagIds) {
      inputs.tagIds[i++] = id;
    }
    double exitTime = Timer.getFPGATimestamp();
    Logger.recordOutput("Input Time/Vision", exitTime - entryTime);
  }

  private static Pose3d parsePose(double[] rawLLArray) {
    return new Pose3d(
        rawLLArray[0],
        rawLLArray[1],
        rawLLArray[2],
        new Rotation3d(
            Units.degreesToRadians(rawLLArray[3]),
            Units.degreesToRadians(rawLLArray[4]),
            Units.degreesToRadians(rawLLArray[5])));
  }

  private Optional<Pose2d> pnpTrigSolve(
      double timestamp,
      double distanceToTarget,
      int fiducialID,
      TargetObservation targetObservation) {
    var headingSampleOpt = headingBuffer.getSample(timestamp);
    if (headingSampleOpt.isEmpty()) {
      return Optional.empty();
    }
    Translation2d camToTag =
        new Translation3d(
                distanceToTarget,
                new Rotation3d(
                    0, -targetObservation.tx().getRadians(), -targetObservation.ty().getRadians()))
            .toTranslation2d();
    Rotation2d headingSample = headingSampleOpt.get();
    var tagPoseOpt = FieldConstants.aprilTags.getTagPose(fiducialID);
    if (tagPoseOpt.isEmpty()) {
      return Optional.empty();
    }
    var tagPose2d = tagPoseOpt.get().toPose2d();

    Translation2d fieldToCameraTranslation = tagPose2d.getTranslation().plus(camToTag.unaryMinus());

    Translation2d camToRobotTranslation =
        robotToCamera.getTranslation().toTranslation2d().unaryMinus().rotateBy(headingSample);

    Pose2d robotPose =
        new Pose2d(fieldToCameraTranslation.plus(camToRobotTranslation), headingSample);

    return Optional.of(robotPose);
  }
}

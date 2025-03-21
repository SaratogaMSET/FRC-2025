// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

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
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/** IO implementation for real Limelight hardware. */
public class VisionIOLimelight implements VisionIO {
  private final Transform3d robotToCamera;

  private final Supplier<Rotation2d> rotationSupplier;
  private final DoubleArrayPublisher orientationPublisher;

  private final DoubleSubscriber latencySubscriber;
  private final DoubleSubscriber txSubscriber;
  private final DoubleSubscriber tySubscriber;
  private final DoubleSubscriber tidSubscriber;
  private final DoubleArraySubscriber megatag1Subscriber;
  private final DoubleArraySubscriber megatag2Subscriber;

  private final TimeInterpolatableBuffer<Rotation2d> headingBuffer =
      TimeInterpolatableBuffer.createBuffer(1.0);

  /**
   * Creates a new VisionIOLimelight.
   *
   * @param name The configured name of the Limelight.
   * @param rotationSupplier Supplier for the current estimated rotation, used for MegaTag 2.
   */
  public VisionIOLimelight(
      String name, Transform3d robotToCamera, Supplier<Rotation2d> rotationSupplier) {
    var table = NetworkTableInstance.getDefault().getTable(name);
    this.robotToCamera = robotToCamera;
    this.rotationSupplier = rotationSupplier;
    orientationPublisher = table.getDoubleArrayTopic("robot_orientation_set").publish();
    latencySubscriber = table.getDoubleTopic("tl").subscribe(0.0);
    txSubscriber = table.getDoubleTopic("tx").subscribe(0.0);
    tySubscriber = table.getDoubleTopic("ty").subscribe(0.0);
    tidSubscriber = table.getDoubleTopic("tid").subscribe(0.0);
    megatag1Subscriber = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[] {});
    megatag2Subscriber =
        table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[] {});
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {

    double entryTime = Timer.getFPGATimestamp();

    // Update connection status based on whether an update has been seen in the last 250ms
    inputs.connected =
        ((RobotController.getFPGATime() - latencySubscriber.getLastChange()) / 1000) < 250;

    // Update target observation
    inputs.latestTargetObservation =
        new TargetObservation(
            Rotation2d.fromDegrees(txSubscriber.get()), Rotation2d.fromDegrees(tySubscriber.get()));

    // Update orientation for MegaTag 2 and Trig Solve
    orientationPublisher.accept(
        new double[] {rotationSupplier.get().getDegrees(), 0.0, 0.0, 0.0, 0.0, 0.0});

    headingBuffer.addSample(Timer.getFPGATimestamp(), rotationSupplier.get());

    NetworkTableInstance.getDefault()
        .flush(); // Increases network traffic but recommended by Limelight

    // Read new pose observations from NetworkTables
    Set<Integer> tagIds = new HashSet<>();
    List<PoseObservation> poseObservations = new LinkedList<>();
    for (var rawSample : megatag1Subscriber.readQueue()) {
      if (rawSample.value.length == 0) continue;
      for (int i = 11; i < rawSample.value.length; i += 7) {
        tagIds.add((int) rawSample.value[i]);
      }

      // Timestamp, based on server timestamp of publish and latency
      double timestamp = rawSample.timestamp * 1.0e-6 - rawSample.value[6] * 1.0e-3;
      // Ambiguity, using only the first tag because ambiguity isn't applicable for multitag
      double ambiguity = rawSample.value.length >= 18 ? rawSample.value[17] : 0.0;
      // Tag count
      int tagCount = (int) rawSample.value[7];

      // Average tag distance
      double avgTagDistance = rawSample.value[9];

      poseObservations.add(
          new PoseObservation(
              // Timestamp, based on server timestamp of publish and latency
              timestamp,

              // 3D pose estimate
              parsePose(rawSample.value),

              // Ambiguity, using only the first tag because ambiguity isn't applicable for multitag
              ambiguity,

              // Tag count
              tagCount,

              // Average tag distance
              avgTagDistance,

              // Observation type
              PoseObservationType.MEGATAG_1));

      var pnpTrigSolveResult =
          pnpTrigSolve(
              timestamp, avgTagDistance, (int) tidSubscriber.get(), inputs.latestTargetObservation);

      if (tagCount == 1 && pnpTrigSolveResult.isPresent()) {
        poseObservations.add(
            new PoseObservation(
                timestamp,
                new Pose3d(pnpTrigSolveResult.get()),
                0.0,
                1,
                avgTagDistance,
                PoseObservationType.TRIG_SOLVE));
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

    // Save tag IDs to inputs objects
    inputs.tagIds = new int[tagIds.size()];
    int i = 0;
    for (int id : tagIds) {
      inputs.tagIds[i++] = id;
    }

    double exitTime = Timer.getFPGATimestamp();
    Logger.recordOutput("Input Time/Vision", exitTime - entryTime);
  }

  /** Parses the 3D pose from a Limelight botpose array. */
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

  /**
   * RUNS PNP TRIG SOLVE TO YIELD A POSE2D ON FIELD. REQUIRES EXPLICITLY ONLY 1 APRILTAG TARGET TO
   * BE SEEN.
   *
   * @param timestamp
   * @param distanceToTarget
   * @param targetObservation
   * @return
   */
  private Optional<Pose2d> pnpTrigSolve(
      double timestamp,
      double distanceToTarget,
      int fiducialID,
      TargetObservation targetObservation) {
    var headingSampleOpt = headingBuffer.getSample(timestamp);
    if (headingSampleOpt.isEmpty()) {
      return Optional.empty();
    }
    Rotation2d headingSample = headingSampleOpt.get();

    Translation2d camToTagTranslation =
        new Translation3d(
                distanceToTarget,
                new Rotation3d(
                    0,
                    -Math.toRadians(targetObservation.ty().getDegrees()),
                    -Math.toRadians(targetObservation.tx().getDegrees())))
            .rotateBy(robotToCamera.getRotation())
            .toTranslation2d()
            .rotateBy(headingSample);

    var tagPoseOpt = FieldConstants.aprilTags.getTagPose(fiducialID);
    if (tagPoseOpt.isEmpty()) {
      return Optional.empty();
    }
    var tagPose2d = tagPoseOpt.get().toPose2d();

    Translation2d fieldToCameraTranslation =
        tagPose2d.getTranslation().plus(camToTagTranslation.unaryMinus());

    Translation2d camToRobotTranslation =
        robotToCamera.getTranslation().toTranslation2d().unaryMinus().rotateBy(headingSample);

    Pose2d robotPose =
        new Pose2d(fieldToCameraTranslation.plus(camToRobotTranslation), headingSample);

    return Optional.of(robotPose);
  }
}

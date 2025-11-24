package frc.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.FieldConstants;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;

public class Vision2IOSim implements VisionIO {
  private static VisionSystemSim visionSim;
  private final PhotonCamera camera;

  private final Supplier<Pose2d> poseSupplier;
  private final PhotonCameraSim cameraSim;
  protected final PhotonPoseEstimator photonPoseEstimator;
  protected final Transform3d robotToCamera;
  private List<PoseObservation> poseObservations;
  private Set<Short> tagIds;

  public Vision2IOSim(String name, Transform3d robotToCamera, Supplier<Pose2d> poseSupplier) {
    camera = new PhotonCamera(name);
    this.poseSupplier = poseSupplier;
    this.robotToCamera = robotToCamera;
    
    cameraSim = new PhotonCameraSim(camera, new SimCameraProperties(), FieldConstants.aprilTags);
    visionSim = new VisionSystemSim("main");
    visionSim.addAprilTags(FieldConstants.aprilTags);
    this.photonPoseEstimator =
        new PhotonPoseEstimator(
            FieldConstants.aprilTags, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, robotToCamera);
    this.photonPoseEstimator.setMultiTagFallbackStrategy(PoseStrategy.PNP_DISTANCE_TRIG_SOLVE);

    tagIds = new HashSet<>();
    poseObservations = new LinkedList<>();
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {

    visionSim.update(poseSupplier.get());
    inputs.connected = camera.isConnected();
    for (var result : camera.getAllUnreadResults()) {
      if (result.hasTargets()) {
        inputs.latestTargetObservation =
            new TargetObservation(
                Rotation2d.fromDegrees(result.getBestTarget().getYaw()),
                Rotation2d.fromDegrees(result.getBestTarget().getPitch()));
      } else {
        inputs.latestTargetObservation = new TargetObservation(new Rotation2d(), new Rotation2d());
      }
      if (result.multitagResult.isPresent()) {
        multiTagPoseObservations(result);
      } else if (!result.targets.isEmpty()) {
        singletagPoseObservation(result);
      }
    }
    inputs.tagIds = tagIds.stream().mapToInt(Short::intValue).toArray();
  }

  public void multiTagPoseObservations(PhotonPipelineResult result) {
    var multitagResult = result.multitagResult.get();
    tagIds.addAll(multitagResult.fiducialIDsUsed);
    // Calculate robot pose
    Transform3d fieldToCamera = multitagResult.estimatedPose.best;
    Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
    Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

    // Calculate average tag distance
    double totalTagDistance = 0.0;
    for (var target : result.targets) {
      totalTagDistance += target.bestCameraToTarget.getTranslation().getNorm();
    }
    // Add observation
    poseObservations.add(
        new PoseObservation(
            result.getTimestampSeconds(), // Timestamp
            robotPose, // 3D pose estimate
            multitagResult.estimatedPose.ambiguity, // Ambiguity
            multitagResult.fiducialIDsUsed.size(), // Tag count
            totalTagDistance / result.targets.size(), // Average tag distance
            PoseObservationType.PHOTONVISION)); // Observation type
  }

  public void singletagPoseObservation(PhotonPipelineResult result) {
    var target = result.targets.get(0);
    tagIds.add((short) target.fiducialId);
    // Calculate robot pose
    var tagPose = FieldConstants.aprilTags.getTagPose(target.fiducialId);
    if (tagPose.isPresent()) {
      Transform3d fieldToTarget =
          new Transform3d(tagPose.get().getTranslation(), tagPose.get().getRotation());
      Transform3d cameraToTarget = target.bestCameraToTarget;
      Transform3d fieldToCamera = fieldToTarget.plus(cameraToTarget.inverse());
      Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
      Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());
      // Add observation
      poseObservations.add(
          new PoseObservation(
              result.getTimestampSeconds(), // Timestamp
              robotPose, // 3D pose estimate
              target.poseAmbiguity, // Ambiguity
              1, // Tag count
              cameraToTarget.getTranslation().getNorm(), // Average tag distance
              PoseObservationType.PHOTONVISION)); // Observation type

      // Photon Pose Estimator for Trig Solve
      photonPoseEstimator.addHeadingData(
          Timer.getFPGATimestamp(), poseSupplier.get().getRotation());
      Optional<EstimatedRobotPose> photonEstimate = photonPoseEstimator.update(result);
      if (photonEstimate.isPresent()) {
        EstimatedRobotPose currentEstimate = photonEstimate.get();
        poseObservations.add(
            new PoseObservation(
                currentEstimate.timestampSeconds,
                currentEstimate.estimatedPose,
                0.0,
                1,
                cameraToTarget.getTranslation().getNorm(),
                PoseObservationType.TRIG_SOLVE));
      }
    }
  }
}

package frc.robot.subsystems.Vision;

import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.FieldConstants;

public class Vision2IOSim implements VisionIO {
  private static VisionSystemSim visionSim;
  private final PhotonCamera camera;

  private final Supplier<Pose2d> poseSupplier;
  private final PhotonCameraSim cameraSim;
  protected final PhotonPoseEstimator photonPoseEstimator;
  private List<PoseObservation> poseObservations;
  private Set<Short> tagIds;
  public Vision2IOSim(
      String name, Transform3d robotToCamera, Supplier<Pose2d> poseSupplier) {
    camera = new PhotonCamera(name);
    this.poseSupplier = poseSupplier;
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
        var target = result.targets.get(0);
        tagIds.add((short) target.fiducialId);
      } else if (!result.targets.isEmpty()) {
        var multitagResult = result.multitagResult.get();
      tagIds.addAll(multitagResult.fiducialIDsUsed);

      }
    }
    inputs.tagIds = tagIds.stream().mapToInt(Short::intValue).toArray();
  }
    
}
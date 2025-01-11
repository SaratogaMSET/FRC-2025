package frc.robot.subsystems.Vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.Constants.VisionConstants;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.estimation.TargetModel;
import org.photonvision.targeting.PhotonPipelineResult;

public class VisionIOReal implements VisionIO {
  private int index;
  PhotonCamera camera;
  Transform3d robotToCamera;

  PhotonPipelineResult result;
  PhotonPoseEstimator photonPoseEstimator;

  /** Creates a IO object to represent a physical hardware camera. */
  public VisionIOReal(int index) {
    this.index = index;
    // Allows for easy organization of multiple cameras.
    switch (index) {
      case 0:
        camera = new PhotonCamera("Chum_Camera");
        robotToCamera = VisionConstants.jawsCamera0;
        break;
      case 1:
        camera = new PhotonCamera("Arducam_9782_14_BR");
        robotToCamera = VisionConstants.jawsCamera1;
        break;
      default:
        throw new RuntimeException("Invalid Index");
    }

    var field = AprilTagFieldLayout.loadField(AprilTagFields.k2024Crescendo);

    photonPoseEstimator =
        new PhotonPoseEstimator(field, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, robotToCamera);
    photonPoseEstimator.setTagModel(TargetModel.kAprilTag36h11);
    photonPoseEstimator.setMultiTagFallbackStrategy(PoseStrategy.LOWEST_AMBIGUITY);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs, Pose3d robotPose) {
    /** Modifies the inputs object, while recieving pose data. */
    var results = camera.getAllUnreadResults();
    if (results.size() > 0) result = results.get(0);
    else return;

    inputs.pipelineResult = result;
    // inputs.latency = result.getLatencyMillis() / 1000;
    inputs.timestamp = result.getTimestampSeconds();
    inputs.averageAmbiguity =
        result.getTargets().stream().mapToDouble((target) -> target.getPoseAmbiguity()).sum()
            / result.getTargets().size();
    inputs.targetCount = result.getTargets().size();
    inputs.estPose = photonPoseEstimator.update(result);
  }

  public int index() {
    return index;
  }
}

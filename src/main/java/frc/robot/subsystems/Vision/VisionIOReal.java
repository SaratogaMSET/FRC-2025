package frc.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.Constants.VisionConstants;
import frc.robot.FieldConstants;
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
        camera = new PhotonCamera("Chum_Camera"); // Objects only
        robotToCamera = VisionConstants.CHUM_CAMERA;
        break;
      case 1:
        camera = new PhotonCamera("Chum_Camera_2");
        robotToCamera = VisionConstants.CHUM_CAMERA_2;
        break;
      default:
        throw new RuntimeException("Invalid Index");
    }

    var field = FieldConstants.aprilTags;

    photonPoseEstimator =
        new PhotonPoseEstimator(field, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, robotToCamera);
    photonPoseEstimator.setTagModel(TargetModel.kAprilTag36h11);
    photonPoseEstimator.setMultiTagFallbackStrategy(PoseStrategy.LOWEST_AMBIGUITY);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs, Pose3d robotPose) {
    /** Modifies the inputs object, while recieving pose data. */
    var results = camera.getAllUnreadResults();
    if (!results.isEmpty()) result = results.get(0);
    else return;

    inputs.pipelineResult = result;
    inputs.timestamp = result.getTimestampSeconds();
    inputs.averageAmbiguity =
        result.getTargets().stream().mapToDouble((target) -> target.getPoseAmbiguity()).sum()
            / result.getTargets().size();
    inputs.targetCount = result.getTargets().size();
    inputs.estPose = photonPoseEstimator.update(result);
    inputs.cameraTransform = robotToCamera;
  }

  public void setPipeline(int pipeline) {
    camera.setPipelineIndex(pipeline);
  }

  public int index() {
    return index;
  }
}

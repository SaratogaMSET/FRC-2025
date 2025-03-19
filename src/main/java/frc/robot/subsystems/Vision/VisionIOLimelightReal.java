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

public class VisionIOLimelightReal implements VisionIO {
  private int index;
  private static String camera_name;

  private Transform3d robotToCamera;

  /** Creates a IO object to represent a physical hardware camera. */
  public VisionIOLimelightReal(int index) {
    this.index = index;
    // Allows for easy organization of multiple cameras.
    switch (index) {
      case 0:
        camera_name = VisionConstants.LLMIDDLE;
        robotToCamera = VisionConstants.CHUM_CAMERA;
        break;
      case 1:
        camera_name = VisionConstants.LLBACK;
        robotToCamera = VisionConstants.CHUM_CAMERA_2;
        break;
      default:
        camera_name = VisionConstants.LLMIDDLE;
        robotToCamera = VisionConstants.CHUM_CAMERA;
        throw new RuntimeException("Invalid Index");
    }

    var field = FieldConstants.aprilTags;
  }

  @Override
  public void updateInputs(VisionIOInputs inputs, Pose3d robotPose) {
    /** Modifies the inputs object, while recieving pose data. */

  }

  public int index() {
    return index;
  }
}

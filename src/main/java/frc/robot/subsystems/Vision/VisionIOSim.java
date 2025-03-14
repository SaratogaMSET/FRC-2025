// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import frc.robot.Constants;
import frc.robot.Robot;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;

/** 8033 + Docs + 6238 */
public class VisionIOSim implements VisionIO {

  public static VisionSystemSim sim = new VisionSystemSim("camera");
  private int index;
  public PhotonPoseEstimator photonPoseEstimator;
  public PhotonPipelineResult result;
  public PhotonCamera camera;
  public PhotonCameraSim cameraSim;
  public SimCameraProperties cameraProperties;
  public Transform3d robotToCam;

  public VisionIOSim(int index) {
    this.index = index;
    try {
      var field = frc.robot.FieldConstants.aprilTags;
      if (sim.getVisionTargets("apriltags") == null) sim.addAprilTags(field);
      cameraProperties = Constants.VisionConstants.CHUM_CAMERA_SIM_CONSTANTS;

      switch (index) {
        case 0:
          camera = new PhotonCamera("SimCam1");

          cameraSim = new PhotonCameraSim(camera, cameraProperties, field);
          robotToCam = Constants.VisionConstants.CHUM_CAMERA;
          // new Transform3d(
          //     -Units.inchesToMeters(12),
          //     Units.inchesToMeters(11),
          //     Units.inchesToMeters(6.5),
          //     new Rotation3d(0, -Units.degreesToRadians(10), Units.degreesToRadians(0)));
          break;
        case 1:
          camera = new PhotonCamera("SimCam2");
          cameraSim = new PhotonCameraSim(camera, cameraProperties, field);
          robotToCam = Constants.VisionConstants.CHUM_CAMERA_2;
          // new Transform3d(
          //     -Units.inchesToMeters(12),
          //     -Units.inchesToMeters(11),
          //     Units.inchesToMeters(6.5),
          //     new Rotation3d(0, -Units.degreesToRadians(12), Units.degreesToRadians(60)));
          break;
        case 2:
          camera = new PhotonCamera("SimCam3");
          cameraSim = new PhotonCameraSim(camera, cameraProperties, field);
          robotToCam =
              new Transform3d(
                  -Units.inchesToMeters(12),
                  -Units.inchesToMeters(11),
                  Units.inchesToMeters(6.5),
                  new Rotation3d(0, -Units.degreesToRadians(14), Units.degreesToRadians(120)));
          break;
        case 3:
          camera = new PhotonCamera("SimCam4");
          cameraSim = new PhotonCameraSim(camera, cameraProperties, field);
          robotToCam =
              new Transform3d(
                  -Units.inchesToMeters(12),
                  -Units.inchesToMeters(11),
                  Units.inchesToMeters(6.5),
                  new Rotation3d(0, -Units.degreesToRadians(16), Units.degreesToRadians(180)));
          break;
        case 4:
          camera = new PhotonCamera("SimCam5");
          cameraSim = new PhotonCameraSim(camera, cameraProperties, field);
          robotToCam =
              new Transform3d(
                  -Units.inchesToMeters(12),
                  -Units.inchesToMeters(11),
                  Units.inchesToMeters(6.5),
                  new Rotation3d(0, -Units.degreesToRadians(18), Units.degreesToRadians(240)));
        case 5:
          camera = new PhotonCamera("SimCam6");
          cameraSim = new PhotonCameraSim(camera, cameraProperties, field);
          robotToCam =
              new Transform3d(
                  -Units.inchesToMeters(12),
                  -Units.inchesToMeters(11),
                  Units.inchesToMeters(6.5),
                  new Rotation3d(0, -Units.degreesToRadians(20), Units.degreesToRadians(300)));
        default:
          throw new RuntimeException("Invalid Camera Index");
      }

      photonPoseEstimator =
          new PhotonPoseEstimator(field, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, robotToCam);
      photonPoseEstimator.setTagModel(TargetModel.kAprilTag36h11);
      photonPoseEstimator.setMultiTagFallbackStrategy(PoseStrategy.LOWEST_AMBIGUITY);

      // Enable the raw and processed streams. These are enabled by default.
      cameraSim.enableRawStream(true);
      cameraSim.enableProcessedStream(true);
      sim.addCamera(cameraSim, robotToCam);
    } catch (Exception e) {
      e.printStackTrace();
    }
  }

  @Override
  public void updateInputs(VisionIOInputs inputs, Pose3d robotPose) {
    /** Modifies the inputs object, while recieving pose data. */
    sim.update(robotPose);

    var results = camera.getAllUnreadResults();

    for (int i = 0; i < results.size(); i++) {
      inputs.pipelineResult.add(results.get(i));
      inputs.timestamp.add(results.get(i).getTimestampSeconds());
      inputs.averageAmbiguity.add(
          results.get(i).getTargets().stream()
                  .mapToDouble((target) -> target.getPoseAmbiguity())
                  .sum()
              / results.get(i).getTargets().size());
      inputs.targetCount.add((double) results.get(i).getTargets().size());
      inputs.estPose.add(photonPoseEstimator.update(results.get(i)));
    }
    inputs.cameraTransform = robotToCam;
  }

  /** A Field2d for visualizing our robot and objects on the field. */
  public Field2d getSimDebugField() {
    if (!Robot.isSimulation()) return null;
    return sim.getDebugField();
  }

  public int index() {
    return index;
  }
}

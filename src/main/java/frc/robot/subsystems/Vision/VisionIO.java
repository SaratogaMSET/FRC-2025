// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Optional;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.targeting.PhotonPipelineResult;

/** Vision interface, holds data for logging and methods to interact with hardware. */
public interface VisionIO {
  public static class VisionIOInputs implements LoggableInputs {
    public ArrayList<Double> timestamp = new ArrayList<>(Arrays.asList(0.0));
    public ArrayList<PhotonPipelineResult> pipelineResult =
        new ArrayList<>(Arrays.asList(new PhotonPipelineResult()));
    public ArrayList<Double> averageAmbiguity = new ArrayList<>(Arrays.asList(0.0));
    public ArrayList<Double> targetCount =
        new ArrayList<>(Arrays.asList(0.0)); // Number of targets seen
    public ArrayList<Pose3d> pose = new ArrayList<>(Arrays.asList(new Pose3d()));
    public Transform3d cameraTransform = new Transform3d();
    public ArrayList<Optional<EstimatedRobotPose>> estPose =
        new ArrayList<>(Arrays.asList(Optional.empty()));
    public ArrayList<Optional<EstimatedRobotPose>> estPoseTrig =
        new ArrayList<>(Arrays.asList(Optional.empty()));

    @Override
    public void toLog(LogTable table) {
      table.put("Timestamp", timestamp.stream().mapToDouble(Double::doubleValue).toArray());
      table.put(
          "Average Ambiguity",
          averageAmbiguity.stream().mapToDouble(Double::doubleValue).toArray());
      table.put(
          "Number of Targets Tracked",
          targetCount.stream().mapToDouble(Double::doubleValue).toArray());
      table.put("Pose", pose.toArray(new Pose3d[pose.size()]));
      table.put("Camera Transform", cameraTransform);
    }

    @Override
    public void fromLog(LogTable table) {
      // TODO: Fix this
      // timestamp = table.get("Timestamp", timestamp);
      // averageAmbiguity = table.get("Average Ambiguity", averageAmbiguity.get(0));
      // targetCount = table.get("Number of Targets Tracked", targetCount);
      // pose = table.get("Pose", pose);
      cameraTransform = table.get("Camera Transform", cameraTransform);
    }
  }

  /**
   * Modifies the inputs object that is passed in, so the subsystems can pull updated data from it.
   * robotPose is for feeding data into simulation
   */
  public default void updateInputs(VisionIOInputs inputs, Pose3d robotPose) {}

  /** Enabled or disabled vision LEDs. */
  public default void setLeds(boolean enabled) {}

  /** Sets the pipeline number. */
  public default void setPipeline(int pipeline) {}

  public default int index() {
    return 0;
  }
}

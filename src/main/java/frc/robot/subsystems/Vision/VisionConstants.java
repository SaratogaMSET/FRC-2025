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

import java.io.IOException;

import org.photonvision.simulation.SimCameraProperties;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Filesystem;
import frc.robot.FieldConstants;

public class VisionConstants {
  // AprilTag layout
  public static AprilTagFieldLayout aprilTagLayout = FieldConstants.aprilTags;

  /* Facing toward the tag */
  public static final Pose3d TEST_POSE3D =
      new Pose3d(new Translation3d(3, 0, 0), new Rotation3d(0, 0, Math.PI));

  // Camera names, must match names configured on coprocessor
  public static String camera0Name = "limelight-m";
  public static String camera1Name = "limelight-b";

  // Robot to camera transforms
  // (Not used by Limelight, configure in web UI instead)

  // LIMELIGHT MIDDLE
  public static final Transform3d robotToCamera0 =
      new Transform3d(
          -Units.inchesToMeters(2.6),
          Units.inchesToMeters(13.25),
          Units.inchesToMeters(6.75),
          new Rotation3d(0, -Units.degreesToRadians(24.45), Units.degreesToRadians(45.1)));

  // LIMELIGHT BACK
  public static Transform3d robotToCamera1 =
      new Transform3d(
          -0.318,
          0.35,
          0.203,
          new Rotation3d(Math.PI, -Units.degreesToRadians(7.5), Units.degreesToRadians(52)));
  
  public static Transform3d robotToCameraChum = 
      new Transform3d(
          0.10795, 
          0.37465, 
          0.117475, 
          new Rotation3d());

  // Basic filtering thresholds
  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.175;

  // For reference, odom baselines are 0.1 meters and 0.1 radians.
  // Standard deviation baselines for vision, for 1 meter distance and 1 tag(before being scaled for
  // distance and # of tags)
  // (Adjusted automatically based on distance and # of tags)
  public static double linearStdDevBaseline = 0.02; // Meters
  public static double angularStdDevBaseline = 0.06; // Radians

  // Standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors =
      new double[] {
        1.0, // Camera 0
        1.0 // Camera 1
      };

  // Multipliers to apply for MegaTag 2 observations. Ignores rotation and cuts the linear std in
  // half (trust it 2x more)
  public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // No rotation data available

  public static SimCameraProperties CHUM_CAMERA_SIM_CONSTANTS;
  public static SimCameraProperties CHUM_CAMERA_2_SIM_CONSTANTS;

  // camera callibrations for the chum cameras
  static {
    try {
      CHUM_CAMERA_SIM_CONSTANTS =
          new SimCameraProperties(
              Filesystem.getDeployDirectory().toPath().resolve("chum-9782.json"), 1280, 800);
      CHUM_CAMERA_2_SIM_CONSTANTS =
          new SimCameraProperties(
              Filesystem.getDeployDirectory().toPath().resolve("chum-9281.json"), 1280, 800);
    } catch (IOException e) {
      throw new RuntimeException(e.getMessage(), e);
    }
  }
}

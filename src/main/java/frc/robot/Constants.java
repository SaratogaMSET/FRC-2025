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

package frc.robot;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import java.io.IOException;
import org.photonvision.simulation.SimCameraProperties;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static final boolean tuningMode = true;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static class DriveConstants {
    // CHOREO THEORETICALS GIVEN 90 AMP CURRENT LIMIT OF FALCON 500 WITH 150 LBS WEIGHT AND 6KGM^2
    // MOI

    /* METERS / SECOND */
    public static final double MAX_LINEAR_VELOCITY = 4.023;
    public static final double MAX_LINEAR_ACCELERATION = 12.355;

    /* RADIANS / SECOND */
    public static final double MAX_ANGULAR_VELOCITY = 10.180;
    public static final double MAX_ANGULAR_ACCELERATION = 57.487;
  }

  public static class VisionConstants {

    /* Facing toward the tag */
    public static final Pose3d TEST_POSE3D =
        new Pose3d(new Translation3d(2, 0, 0), new Rotation3d(0, 0, Math.PI));

    // CHUM
    public static final Transform3d CHUM_CAMERA =
        new Transform3d(
            -Units.inchesToMeters(0.75),
            0,
            Units.inchesToMeters(11.12),
            new Rotation3d(Math.PI, -Units.degreesToRadians(17), 0));
    public static final Transform3d GAMEPIECE_CAMERA = new Transform3d(0, 0, 0, new Rotation3d());

    /*public static final Matrix<N3, N3> camIntrinsics = MatBuilder.fill(Nat.N3(), Nat.N3(),
      908.7462877, 0, 691.4241425,
        0, 907.8447524, 358.590463,
        0, 0, 1
    );
    public static final Matrix<N8, N1> distCoeffs = MatBuilder.fill(Nat.N8(), Nat.N1(),
    0.0328609075, -0.05971439258, 0.0007405181398,
    -0.001287680115, -0.01398320239, -0.002770247924,
    -0.01337334355, -0.00965834347
    );*/
    public static SimCameraProperties CHUM_CAMERA_SIM_CONSTANTS;

    static {
      try {
        CHUM_CAMERA_SIM_CONSTANTS = new SimCameraProperties("chum-9782.json", 1280, 800);
      } catch (IOException e) {
        throw new RuntimeException(e.getMessage(), e);
      }
    }

    public static final double distanceFactor = 0.5;

    public static final Matrix<N3, N1> stateSTD = VecBuilder.fill(0.25, 0.25, 0.01); // 0.995
    public static final Matrix<N3, N1> visDataSTD =
        VecBuilder.fill(0.25, 0.25, 0.25); // This gets filtered by scaling std's and whatnot.

    public static final double ALIGNMENT_ALLOWED_TOLERANCE_TRANSLATIONAL = 0.1; // meters
    public static final double ALIGNMENT_ALLOWED_TOLERANCE_ROTATIONAL = 0.122; // radians

    public static double xyCoeff = 0.01; // TODO: FIX, THESE VALUES ARE NOT TUNED
    public static double rotationCoeff = 0.01; // TODO: FIX, THESE VALUES ARE NOT TUNED
  }

  public static class ElevatorConstants {
    public static final int CLIMB_RIGHT_MOTOR = 46;
    public static final int CLIMB_LEFT_MOTOR = 45;

    public static final double kP = 35; // 8
    public static final double kD = 0.0;
    public static final double kV = 0.0; // 0.2
    public static final double kA = 0.0; // 0.2
    public static final double kS = 0.0;
    public static final double kG = 0.15; // 0.1
    public static final double maxV = 12;

    // TODO: ASK HARDWARE
    public static final double carriageMassKg = Units.lbsToKilograms(2);
    public static final double drumRadiusMeters = Units.inchesToMeters(0.75);
    public static final double kMotorGearing = 15.0;
    public static final double SOFT_LIMIT_HEIGHT = Units.inchesToMeters(25);
    public static final double HARD_LIMIT_HEIGHT =
        Units.inchesToMeters(25); // TODO: Height Limits are subject to change. Updated 1/31

    public static class Sim {
      public static final double kP = 25;
      public static final double kD = 0;
      public static final double kV = 31.11; // 4.15
      public static final double kA = 0.01;
      public static final double kS = 0.0;
      public static final double kG = 0.0144445;
    }
  }
}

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

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static final boolean tuningMode = true;

  public static String CANBus = "";

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static class BuildConstants {
    public static final String MAVEN_NAME = "";
    public static final String BUILD_DATE = "";
    public static final String GIT_SHA = "";
    public static final String GIT_DATE = "";
    public static final String GIT_BRANCH = "";
    public static final int DIRTY = 0;
  }

  public static class Claw {
    public static final double clawMOI = 1;
    public static final double clawGearing = 1;
    public static final int IR_GATE = 0;
    public static double intakeTolerance = 0.4;

    public static class Pneumatics {
      public static class clamp {
        public static final int module = 0;
        public static final int fwd = 0;
        public static final int rev = 0;
      }

      public static class launch {
        public static final int module = 0;
        public static final int fwd = 0;
        public static final int rev = 0;
      }
    }

    public static class Real {
      public static final double kP = 0;
      public static final double ki = 0;
      public static final double kD = 0;
      public static final double kF = 0;
      public static final double kV = 0;
      public static final double kA = 0;
    }

    public static class Sim {
      public static final double kP = 0;
      public static final double ki = 0;
      public static final double kD = 0;
      public static final double kF = 0;
      public static final double kV = 0;
      public static final double kA = 0;
    }

    public static class left {
      public static final int motorPort = 0;
      public static final int EncoderPort = 0;
    }

    public static class right {
      public static final int motorPort = 0;
      public static final int EncoderPort = 0;
    }
  }

  public static class Arm {
    public static final double rootXInches = 50;
    public static final double rootYInches = 10;
    public static final double gearRatio = 50;

    public static class LowerArm {
      public static final double legnth = 25;
      public static final double mass = 20;
      public static final double minAngleDegrees = -360;
      public static final double maxAngleDegrees = 360;
      public static final double startingAngleDegrees = 45;

      public static final int motorPort = 0;
      public static final int EncoderPort = 0;

      public static final double defaultGoalStateDegree = 45;

      public static final double rootXInches = 7.35;
      public static final double rootYInches = 10;
    }

    public static class UpperArm {
      public static final double legnth = 20;
      public static final double mass = 20;
      public static final double minAngleDegrees = -360;
      public static final double maxAngleDegrees = 360;
      public static final double startingAngleDegrees = 45;

      public static final int motorPort = 0;
      public static final int EncoderPort = 0;

      public static final double defaultGoalStateDegree = 45;
    }

    public static class Hand {
      public static final double legnth = 5;
      public static final double mass = 20;
      public static final double minAngleDegrees = -360;
      public static final double maxAngleDegrees = 360;
      public static final double startingAngleDegrees = 45;

      public static final int motorPort = 0;
      public static final int EncoderPort = 0;

      public static final double defaultGoalStateDegree = 45;
    }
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

    public static final double distanceFactor = 0.5;

    public static final Matrix<N3, N1> stateSTD = VecBuilder.fill(0.25, 0.25, 0.01); // 0.995
    public static final Matrix<N3, N1> visDataSTD =
        VecBuilder.fill(0.25, 0.25, 0.25); // This gets filtered by scaling std's and whatnot.

    public static final double ALIGNMENT_ALLOWED_TOLERANCE_TRANSLATIONAL = 0.1; // meters
    public static final double ALIGNMENT_ALLOWED_TOLERANCE_ROTATIONAL = 0.122; // radians

    public static double xyCoeff = 0.01; // TODO: FIX, THESE VALUES ARE NOT TUNED
    public static double rotationCoeff = 0.01; // TODO: FIX, THESE VALUES ARE NOT TUNED
  }
}

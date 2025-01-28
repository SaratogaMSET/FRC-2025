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
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import java.util.AbstractMap;
import java.util.Map;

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

  public static class Gravity {
    public static final double EAST_BAY = -9.79972;
    public static final double SARATOGA = -9.79881;
    public static final double SF = -9.79980;
    public static final double HOUSTON = -9.79302;
  }

  public static class Claw {
    public static final double CLAW_MOI = 1;
    public static final double CLAW_GEARING = 1;
    public static final int IR_GATE = 0;
    public static double INTAKE_TOLERANCE = 0.4;

    static Map.Entry<Double, Double> point1 =
        new AbstractMap.SimpleEntry<Double, Double>(7.0, Units.degreesToRadians(85.0));
    static Map.Entry<Double, Double> point2 =
        new AbstractMap.SimpleEntry<Double, Double>(6.0, Units.degreesToRadians(80.0));
    static Map.Entry<Double, Double> point3 =
        new AbstractMap.SimpleEntry<Double, Double>(5.0, Units.degreesToRadians(75.0));
    static Map.Entry<Double, Double> point4 =
        new AbstractMap.SimpleEntry<Double, Double>(3.0, Units.degreesToRadians(70.0));
    static Map.Entry<Double, Double> point5 =
        new AbstractMap.SimpleEntry<Double, Double>(2.0, Units.degreesToRadians(65.0));
    static Map.Entry<Double, Double> point6 =
        new AbstractMap.SimpleEntry<Double, Double>(1.0, Units.degreesToRadians(60.0));
    public static InterpolatingDoubleTreeMap mapRadians =
        InterpolatingDoubleTreeMap.ofEntries(point1, point2, point3, point4, point5, point6);

    public static class Pneumatics {
      public static class Clamp {
        public static final int MODULE = 0;
        public static final int FWD = 0;
        public static final int REV = 0;
      }

      public static class Launch {
        public static final int MODULE = 0;
        public static final int FWD = 0;
        public static final int REV = 0;
      }
    }

    public static class Real {
      public static final double kP = 0;
      public static final double kI = 0;
      public static final double kD = 0;
      public static final double kF = 0;
      public static final double kV = 0;
      public static final double kA = 0;
    }

    public static class Sim {
      public static final double kP = 0;
      public static final double kI = 0;
      public static final double kD = 0;
      public static final double kF = 0;
      public static final double kV = 0;
      public static final double kA = 0;
    }

    public static class Left {
      public static final int MOTOR_PORT = 0;
      public static final int ENCODER_PORT = 0;
    }

    public static class Right {
      public static final int MOTOR_PORT = 0;
      public static final int ENCODER_PORT = 0;
    }
  }

  public static class Arm {
    public static final double ROOT_X_INCHES = 50;
    public static final double ROOT_Y_INCHES = 10;
    public static final double GEAR_RATIO = 50;

    public static final double LEGNTH = 25;
    public static final double MASS = 20;
    public static final double MIN_ANGLE_DEGREES = -360;
    public static final double MAX_ANGLE_DEGREES = 360;
    public static final double STARTING_ANGLE_DEGREES = 45;

    public static final int MOTOR_PORT = 0;
    public static final int ENCODER_PORT = 0;

    public static final double DEFAULT_GOAL_STATE_DEGREES = 45;

    // public static class LowerArm {
    //   public static final double LEGNTH = 25;
    //   public static final double MASS = 20;
    //   public static final double MIN_ANGLE_DEGREES = -360;
    //   public static final double MAX_ANGLE_DEGREES = 360;
    //   public static final double STARTING_ANGLE_DEGREES = 45;

    //   public static final int MOTOR_PORT = 0;
    //   public static final int ENCODER_PORT = 0;

    //   public static final double DEFAULT_GOAL_STATE_DEGREES = 45;

    //   public static final double ROOT_X_INCHES = 7.35;
    //   public static final double ROOT_Y_INCHES = 10;
    // }

    // public static class UpperArm {
    //   public static final double LEGNTH = 20;
    //   public static final double MASS = 20;
    //   public static final double MIN_ANGLE_DEGREES = -360;
    //   public static final double MAX_ANGLE_DEGREES = 360;
    //   public static final double STARTING_ANGLE_DEGREES = 45;

    //   public static final int MOTOR_PORT = 0;
    //   public static final int ENCODER_PORT = 0;

    //   public static final double DEFAULT_GOAL_STATE_DEGREES = 45;
    // }

    // public static class Hand {
    //   public static final double LENGTH = 5;
    //   public static final double MASS = 20;
    //   public static final double MIN_ANGLE_DEGREES = -360;
    //   public static final double MAX_ANGLE_DEGREES = 360;
    //   public static final double STARTING_ANGLE_DEGREES = 45;

    //   public static final int MOTOR_PORT = 0;
    //   public static final int ENCODER_PORT = 0;

    //   public static final double DEFAULT_GOAL_STATE_DEGREE = 45;
    // }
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

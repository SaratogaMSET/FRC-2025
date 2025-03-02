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
import edu.wpi.first.wpilibj.Filesystem;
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
    // CHOREO THEORETICALS GIVEN 90 AMP CURRENT LIMIT OF FALCON 500 WITH 150 LBS
    // WEIGHT AND 6KGM^2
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
        new Pose3d(new Translation3d(3, 0, 0), new Rotation3d(0, 0, Math.PI));

    public static final Transform3d CHUM_CAMERA =
        new Transform3d(
            -Units.inchesToMeters(0.75),
            0,
            Units.inchesToMeters(11.12),
            new Rotation3d(Math.PI, -Units.degreesToRadians(17), 0));

    public static final Transform3d CHUM_CAMERA_2 =
        new Transform3d(
            Units.inchesToMeters(12.7),
            -Units.inchesToMeters(11.75),
            Units.inchesToMeters(8.5),
            new Rotation3d(Math.PI, -Units.degreesToRadians(17.5), Units.degreesToRadians(30)));

    public static final Transform3d GAMEPIECE_CAMERA = new Transform3d(0, 0, 0, new Rotation3d());

    public static SimCameraProperties CHUM_CAMERA_SIM_CONSTANTS;
    public static SimCameraProperties CHUM_CAMERA_2_SIM_CONSTANTS;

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

    public static final double distanceFactor = 0.5;

    public static final Matrix<N3, N1> stateSTD = VecBuilder.fill(0.25, 0.25, 0.01); // 0.995
    public static final Matrix<N3, N1> visDataSTD =
        VecBuilder.fill(0.25, 0.25, 0.25); // This gets filtered by scaling
    // std's and whatnot.

    public static final double ALIGNMENT_ALLOWED_TOLERANCE_TRANSLATIONAL = 0.1; // meters
    public static final double ALIGNMENT_ALLOWED_TOLERANCE_ROTATIONAL = 0.122; // radians

    public static double xyCoeff = 0.01; // TODO: FIX, THESE VALUES ARE NOT TUNED
    public static double rotationCoeff = 0.01; // TODO: FIX, THESE VALUES ARE NOT TUNED
  }

  public static class ElevatorConstants {
    public static final int CLIMB_RIGHT_MOTOR = 56;
    public static final int CLIMB_LEFT_MOTOR = 55;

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
    public static final double kMotorGearing = 12.0;
    public static final double SOFT_LIMIT_HEIGHT = Units.inchesToMeters(25);
    public static final double HARD_LIMIT_HEIGHT =
        Units.inchesToMeters(25); // TODO: Height Limits are subject to

    public static class Sim {
      public static final double kP = 9.1;
      public static final double kD = 0;
      public static final double kV = 15.18; // 4.15
      public static final double kA = 0.01;
      public static final double kS = 0.0;
      public static final double kG = 0.0144445;
    }
  }

  public static class CoralConstants {
    // Center of Laterator at 0 meters extended, elevator fully down. tranform relative to robot
    // center.
    public static Transform3d LATERATOR_TO_CENTER_OF_ROBOT =
        new Transform3d(
            Units.inchesToMeters(-0.75),
            Units.inchesToMeters(6),
            Units.inchesToMeters(30),
            new Rotation3d());

    public static class CoralArmConstants {
      // Mass = 7 pounds, 20 inches -> Units.inchesToMeters(), 1/3. I(MOI) =
      // (1/3) * Units.poundsTokg(7) * units.inchestometers(20) *
      public static final int K_MOTOR_PORT = 46; // TODO: GET VALUE FROM HARDWARE
      public static final int K_ENCODER_PORT = 45; // TODO: GET VALUE FROM HARDWARE

      public static final double K_SENSOR_TO_MECHANISM = 30.0; // TODO: GET VALUE FROM HARDWARE
      public static final double K_ROTOR_TO_SENSOR = 1.0; // TODO: GET VALUE FROM HARDWARE
      public static final double K_MOTOR_GEARING =
          K_SENSOR_TO_MECHANISM * K_ROTOR_TO_SENSOR; // TODO: GET VALUE FROM HARDWARE

      public static final double ARM_LENGTH = Units.inchesToMeters(21); // This is in meters
      public static final double JKG_METERS_SQUARED =
          ARM_LENGTH * ARM_LENGTH * Units.lbsToKilograms(5) * 1 / 3; // TODO: get from hw

      public static final double MIN_ANGLE =
          Units.degreesToRadians(-130); // TODO: Get actual min angle
      public static final double MAX_ANGLE =
          Units.degreesToRadians(130); // TODO: Get actual max angle

      public static final double TIME_TO_GOAL = 0.511;

      // simulation
      public class Sim {
        // public static final double kP = 2;
        // public static final double kD = 0.01;
        // public static final double kV = 0.45;
        // public static final double kG = 0.36;
        // public static final double kA = 0.01;
        public static final double kP = 1.88;
        public static final double kD = 0.0095;
        public static final double kV = 0.46;
        public static final double kG = 0.36;
        public static final double kA = 0.01;
      }

      // real
      public class Real {
        public static final double kP = 1;
        public static final double kD = 0.00;
        public static final double kV = 0.0;
        public static final double kG = 0.63;
        public static final double kA = 0.0;
      }
    }

    /* ZERO IS DEFINED AS IDLE POSITION/PICKUP POSITION */
    public static class CoralStrafeConstants {
      public static final int K_MOTOR_PORT = 47; // TODO: GET VALUE FROM HARDWARE
      public static final int K_ENCODER_PORT = 48; // TODO: GET VALUE FROM HARDWARE
      // (Ratio to spool not to the actual mechanism)
      public static final double K_SENSOR_TO_MECHANISM = 30.0; // TODO: GET VALUE FROM HARDWARE
      public static final double K_ROTOR_TO_SENSOR = 1.0;
      public static final double K_MOTOR_GEARING =
          K_SENSOR_TO_MECHANISM * K_ROTOR_TO_SENSOR; // TODO: GET VALUE FROM HARDWARE

      public static final double ARM_LENGTH = Units.inchesToMeters(20); // This is in meters
      public static final double CARRIAGE_METERS_KG =
          Units.lbsToKilograms(8.5); // TODO: GET VALUE FROM CAD/HARDWARE and
      // dont leave it as 649
      public static final double MIN_HEIGHT =
          0; // TODO: Get actual min height. Not height but rather horizontal strafe
      // distances
      public static final double MAX_HEIGHT =
          Units.inchesToMeters(10.25); // TODO: Get actual max height
      public static final double DRUM_RADIUS_METERS = 0.2827; // TODO: Update later
      // simulation

      public class Sim {
        public static final double kP = 60;
        public static final double kD = 0.00;
        public static final double kV = 7.62;
      }

      // real
      public class Real {
        public static final double kP = 1;
        public static final double kD = 0.00;
        public static final double kV = 0.0;
        public static final double kA = 0.0;
        public static final double kS = 0.0;
      }
    }
  }

  public static class GroundIntakeConstants {
    public static final double ARM_LENGTH = Units.inchesToMeters(14); // This is in meters
    public static final double JKG_METERS_SQUARED =
        ARM_LENGTH
            * ARM_LENGTH
            * Units.lbsToKilograms(6.49)
            * 1
            / 3; // TODO: GET VALUE FROM CAD/HARDWARE and dont leave it as 649

    public static final int K_MOTOR_PORT = 6; // TODO: GET VALUE FROM HARDWARE
    public static final int K_ENCODER_PORT = 9; // TODO: GET VALUE FROM HARDWARE

    public static final double MIN_ANGLE =
        -Units.degreesToRadians(35); // TODO: Get actual min angle
    public static final double MAX_ANGLE =
        Units.degreesToRadians(135); // TODO: Get actual max angle
    public static final double TIME_TO_GOAL = 0.339;

    public static final double K_SENSOR_TO_MECHANISM = 20.0; // TODO: GET VALUE FROM HARDWARE
    public static final double K_ROTOR_TO_SENSOR = 1.0; // TODO: GET VALUE FROM HARDWARE
    public static final double K_MOTOR_GEARING =
        K_SENSOR_TO_MECHANISM * K_ROTOR_TO_SENSOR; // TODO: GET VALUE FROM HARDWARE

    // simulation
    public class Sim {
      // old
      // public static final double kP = 1.2;
      // public static final double kD = 0.00;
      // public static final double kV = 0.22;
      // public static final double kG = 0.65;

      // new
      public static final double kP = 3.5;
      public static final double kD = 0.125;
      public static final double kV = 0.18;
      public static final double kG = 0.65;
    }

    // real
    public class Real {
      public static final double kP = 1;
      public static final double kD = 0.00;
      public static final double kV = 0.0;
      public static final double kG = 0.051;
      public static final double kA = 0.0;
    }
  }

  public static class RollerConstants {
    public static final double INTAKE_JKG_METERS_SQUARED =
        ((0.1 * 5 * Units.inchesToMeters(4) * Units.inchesToMeters(4)) / 2);
    public static final double FEEDER_JKG_METERS_SQUARED = 0.01858;
    // ((0.1 * Units.inchesToMeters(2) * Units.inchesToMeters(2)) / 2);

    public static final double K_LOWER_MOTOR_GEARING = 1.0;
    public static final double K_UPPER_MOTOR_GEARING = 60.0;
    public static final int K_INTAKE_MOTOR_PORT = 12;
    public static final int K_FEEDER_MOTOR_PORT = 13;
    public static final int IR_GATE = 0;
    public static final double NEUTRAL_VOLTAGE = 0.0;
  }
}

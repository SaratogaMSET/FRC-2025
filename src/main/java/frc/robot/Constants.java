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

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.subsystems.Coral.Arm.Arm;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
  public static final String CAN_BUS = "649-Robot-CANivore";

  public static final boolean tuningMode = true;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static class Gravity {
    public static final double EAST_BAY = 9.79972;
    public static final double SARATOGA = 9.79881;
    public static final double SF = 9.79980;
    public static final double HOUSTON = 9.79302;
  }

  public static final double GRAVITY = Gravity.SARATOGA;

  public static class DriveConstants {
    // CHOREO THEORETICALS GIVEN 90 AMP CURRENT LIMIT OF FALCON 500 WITH 150 LBS
    // WEIGHT AND 6KGM^2

    /* METERS / SECOND */
    public static final double MAX_LINEAR_VELOCITY = 4.023;
    public static final double MAX_LINEAR_ACCELERATION = 12.355;

    /* RADIANS / SECOND */
    public static final double MAX_ANGULAR_VELOCITY = 10.180;
    public static final double MAX_ANGULAR_ACCELERATION = 57.487;
  }

  public static class ElevatorConstants {
    public static final int CLIMB_RIGHT_MOTOR = 56;
    public static final int CLIMB_LEFT_MOTOR = 55;
    public static final int SERVO_PORT_PWM = 9;

    public static final double kP = 35; // 8
    public static final double kD = 0.0;
    public static final double kV = 0.0; // 0.2
    public static final double kA = 0.0; // 0.2
    public static final double kS = 0.0;
    public static final double kG = 0.15; // 0.1
    public static final double maxV = 12;

    public static final double carriageMassKg = Units.lbsToKilograms(2);
    public static final double drumRadiusMeters = Units.inchesToMeters(0.75);
    public static final double kMotorGearing = 12.0;
    public static final double SOFT_LIMIT_HEIGHT = 0.6976438;
    public static final double HARD_LIMIT_HEIGHT = 0.6976438;

    public static class Sim {
      public static final double kP = 160;
      public static final double kD = 0.01;
      public static final double kV = 2; // 6.89
      public static final double kA = 0.01;
      public static final double kS = 0.0;
      public static final double kG = 0.0144445;
    }
  }

  public static class CoralConstants {
    // Center of arm end effector projected down to the plane of the arm base at IDLE position for
    // strafe, elevator fully down.
    // transform relative to robot center
    public static Transform3d LATERATOR_TO_CENTER_OF_ROBOT =
        new Transform3d(
            Units.inchesToMeters(4),
            Units.inchesToMeters(6.75),
            Units.inchesToMeters(30.5),
            new Rotation3d());

    public static class CoralArmConstants {
      // Mass = 7 pounds, 20 inches -> Units.inchesToMeters(), 1/3. I(MOI) =
      // (1/3) * Units.poundsTokg(7) * units.inchestometers(20) *

      public static final int K_MOTOR_PORT = 50;
      public static final int K_ENCODER_PORT = 52;

      public static final double K_SENSOR_TO_MECHANISM = 1.0;
      public static final double K_ROTOR_TO_SENSOR = 45.0;
      public static final double K_MOTOR_GEARING = K_SENSOR_TO_MECHANISM * K_ROTOR_TO_SENSOR;

      public static final double ARM_LENGTH = Units.inchesToMeters(21); // This is in meters
      public static final double JKG_METERS_SQUARED =
          ARM_LENGTH * ARM_LENGTH * Units.lbsToKilograms(5) * 1 / 3;

      public static final double MIN_ANGLE = Arm.INTERMEDIATE_SCOREL2 - 0.01;
      public static final double MAX_ANGLE = 2.22;

      public static final double TIME_TO_GOAL = 0.511;

      // simulation
      public class Sim {
        public static final double kP = 10;
        public static final double kD = 0.2;
        public static final double kV = 0.6;
        public static final double kG = 0.34;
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
      public static final int K_MOTOR_PORT = 51;
      public static final int LIMIT_SWITCH_DIO = 1;
      // (Ratio to spool not to the actual mechanism)
      public static final double K_SENSOR_TO_MECHANISM = 5;
      public static final double K_ROTOR_TO_SENSOR = 1;
      public static final double K_MOTOR_GEARING =
          K_SENSOR_TO_MECHANISM * K_ROTOR_TO_SENSOR; // TODO: GET VALUE FROM HARDWARE

      public static final double CARRIAGE_MASS_KG = Units.lbsToKilograms(9);

      public static final double MIN_HEIGHT = 0;
      // Not height but rather horizontal strafe distances
      public static final double MAX_HEIGHT = 0.2921; // TODO: Get actual max height
      public static final double DRUM_RADIUS_METERS = Units.inchesToMeters(0.77);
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

    public static final int K_MOTOR_PORT = 54;
    public static final int K_ENCODER_DIO = 0;

    public static final double MIN_ANGLE = 0.112;
    // -Units.degreesToRadians(-35); // TODO: Get actual min angle
    public static final double MAX_ANGLE = 1.570;
    // Units.degreesToRadians(135); // TODO: Get actual max angle
    public static final double TIME_TO_GOAL = 0.339;

    public static final double K_SENSOR_TO_MECHANISM = 50; // TODO: GET VALUE FROM HARDWARE
    public static final double K_ROTOR_TO_SENSOR = 1.0; // TODO: GET VALUE FROM HARDWARE
    public static final double K_MOTOR_GEARING =
        K_SENSOR_TO_MECHANISM * K_ROTOR_TO_SENSOR; // TODO: GET VALUE FROM HARDWARE

    // simulation
    public class Sim {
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

    public static final double K_LOWER_MOTOR_GEARING = 1.0;
    public static final double K_UPPER_MOTOR_GEARING = 60.0;
    public static final int K_INTAKE_MOTOR_PORT = 12;
    public static final int K_FEEDER_MOTOR_PORT = 13;

    public static final int MICKEY_MOUSE_DIO = 2;
  }

  public static final class ClimberConstants {
    public static final int CLIMBER_MOTOR_ID = 7;
    public static final int CLIMBER_MOTOR_CURRENT_LIMIT = 60;
    public static final double CLIMBER_MOTOR_VOLTAGE_COMP = 12;
    public static final double CLIMBER_SPEED_DOWN = -0.5;
    public static final double CLIMBER_SPEED_UP = 0.5;
    public static final double K_MOTOR_GEARING = 0.5; // TODO
    public static final double JKG_METERS_SQUARED = 0.5; // TODO
    public static final double CLIMB_LENGTH = 0.5; // TODO
    public static final double MIN_ANGLE = 0; // TODO
    public static final double MAX_ANGLE = 1; // TODO
    public static final double TIME_TO_GOAL = 0.5; // TODO

    public class Sim {
      public static final double kP = 1;
      public static final double kD = 0.00;
      public static final double kV = 0.0;
      public static final double kG = 0.00;
      public static final double kA = 0.0;
    }

    public class Real {
      public static final double kP = 1;
      public static final double kD = 0.00;
      public static final double kV = 0.0;
      public static final double kG = 0.00;
      public static final double kA = 0.0;
    }
  }
}

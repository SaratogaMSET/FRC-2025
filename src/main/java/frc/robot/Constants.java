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

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static class Vision {
    // back left camera for jaws
    public static final Transform3d jawsCamera0 =
        new Transform3d(
            -Units.inchesToMeters(9.25),
            // (SwerveSubsystem.TRACK_WIDTH_Y / 2),
            10, // temp for build
            Units.inchesToMeters(8.25),
            new Rotation3d(Math.PI, -Math.toRadians(17.5), Math.toRadians(210)));
    // back right camera for jaws
    public static final Transform3d jawsCamera1 =
        new Transform3d(
            new Translation3d(
                (-Units.inchesToMeters(9.25)),
                // (-SwerveSubsystem.TRACK_WIDTH_Y / 2),
                10, // temp for build
                Units.inchesToMeters(8.25)),
            new Rotation3d(Math.PI, -Math.toRadians(17.5), Math.toRadians(150)));

    public static final double distanceFactor = 0.5;

    public static final Transform3d robotToCam14 =
        new Transform3d(
            new Translation3d(
                Units.inchesToMeters(9.75),
                -Units.inchesToMeters(13.5),
                Units.inchesToMeters(10.5)),
            new Rotation3d(
                Math.toRadians(20),
                0,
                Math.toRadians(
                    135))); // Cam mounted facing forward, half a meter forward of center, half a
    // meter up from center.
    public static final Transform3d robotToCam11 =
        new Transform3d(
            new Translation3d(
                -Units.inchesToMeters(1), -Units.inchesToMeters(13.5), Units.inchesToMeters(11.3)),
            new Rotation3d(
                Math.toRadians(20),
                0,
                Math.toRadians(
                    45))); // Cam mounted facing forward, 3 forward of center,15 inches left of
    // center, 17 up from center.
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
    public static final int LEFTSERVO_CHANNEL = 3; // TODO: CHANGE WHEN WE KNOW THE CHANNEL
    public static final int RIGHTSERVO_CHANNEL = 4;
    public static final int HALLEFFECT = 2;
    public static final double SOFT_LIMIT_HEIGHT =
        Units.inchesToMeters(31.5 + 10); // max is 1.02235
    public static final double HARD_LIMIT_HEIGHT =
        Units.inchesToMeters(31.5); // TODO: Height Limits are subject to change

    public static final double ClimbHeight = Units.inchesToMeters(31.5 + 7);
    // for below constant: 0.0 (going down all the way) would make this redudant so
    // this is to a
    // constant to help us only go down partway
    public static final double HangHeight = Units.inchesToMeters(10);

    public static final double kP = 35; // 8
    public static final double kD = 0.0;
    public static final double kV = 0.0; // 0.2
    public static final double kA = 0.0; // 0.2
    public static final double kS = 0.0;
    public static final double kG = 0.15; // 0.1
    public static final double maxV = 5;

    public static final double carriageMassKg = 5.443;
    public static final double drumRadiusMeters = 0.0381;
    public static final double kMotorGearing = 25.0;

    public static class Sim {
      public static int counter = 1;
      public static double step = 1.0 / 3.0;
      public static final double kP = 5;
      public static final double kD = 0.5;
      public static final double kV = 0.5;
      public static final double kA = 0.5;
      public static final double kS = 0.0;
      public static final double kG = 0.104;
    }
  }
}

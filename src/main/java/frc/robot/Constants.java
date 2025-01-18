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

import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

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
}

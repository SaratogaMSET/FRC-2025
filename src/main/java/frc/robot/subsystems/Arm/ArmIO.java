package frc.robot.subsystems.Arm;

import org.littletonrobotics.junction.AutoLog;

public interface ArmIO {
  @AutoLog
  class ArmIOInputs {
    public boolean claw;

    public double armRad;
    public double armRadPerSec;

    public double armVoltage = 0.0;
    public double armCurrent = 0.0;

    public double armTemp;

    public double strafeMeters;
    public double strafeMetersPerSec;

    public double strafeVoltage = 0.0;
    public double strafeCurrent = 0.0;

    public double strafeTemp;
  }

  public default void updateInputs(ArmIOInputs inputs) {}

  public default void setPositionVoltage(
      double armTarget,
      double additionalVoltageArm,
      double strafeTarget,
      double additionalVoltageStrafe) {}

  public default void setPositionVoltage(double armTarget, double strafeTarget) {}

  public default void setProfiledMotionMagicTorque(
      double armTarget,
      double additionalCurrentArm,
      double strafeTarget,
      double additionalCurrentStrafe) {}

  public default void setProfiledMotionMagicTorque(double armTarget, double strafeTarget) {}

  public default void setVoltage(double armVoltage, double strafeVoltage) {}

  public default void setArmVoltage(double armVoltage) {}

  public default void setStrafeVoltage(double strafeVoltage) {}

  public default void resetStrafeEncoder() {}

  public default void setClaw(boolean claw) {}
}

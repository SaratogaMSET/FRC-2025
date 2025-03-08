package frc.robot.subsystems.Coral.Arm;

import org.littletonrobotics.junction.AutoLog;

public interface ArmIO {
  @AutoLog
  class ArmIOInputs {
    // public boolean claw;

    public double armRad;
    public double armRadPerSec;

    public double armVoltage = 0.0;
    public double armTorqueCurrent = 0.0;
    public double armSupplyCurrent = 0.0;

    public double armTemp;

    // public double strafeMeters;
    // public double strafeMetersPerSec;

    // public double strafeVoltage = 0.0;
    // public double strafeTorqueCurrent = 0.0;
    // public double strafeSupplyCurrent = 0.0;

    // public double strafeTemp;
  }

  public default void updateInputs(ArmIOInputs inputs) {}

  // public default void setMotionMagicVoltage(
  //     double armTarget,
  //     double additionalVoltageArm,
  //     double strafeTarget,
  //     double additionalVoltageStrafe) {}

  // public default void setMotionMagicVoltage(double armTarget, double strafeTarget) {}

  // public default void setMotionMagicVoltageArm(double armTarget, double additionalVoltageArm) {}

  // public default void setMotionMagicVoltageArm(double armTarget) {}

  // public default void setMotionMagicVoltageStrafe(
  //     double strafeTarget, double additionalVoltageStrafe) {}

  // public default void setMotionMagicVoltageStrafe(double strafeTarget) {}

  public default void setMotionMagicVoltage(double armTarget, double additionalVoltageArm) {}

  public default void setMotionMagicVoltage(double armTarget) {}

  public default void setMotionMagicVoltageSlow(double armTarget, double additionalVoltageArm) {}

  public default void setMotionMagicVoltageSlow(double armTarget) {}

  // public default void setPositionVoltage(
  //     double armTarget,
  //     double additionalVoltageArm,
  //     double strafeTarget,
  //     double additionalVoltageStrafe) {}

  // public default void setPositionVoltage(double armTarget, double strafeTarget) {}

  // public default void setProfiledMotionMagicTorque(
  //     double armTarget,
  //     double additionalCurrentArm,
  //     double strafeTarget,
  //     double additionalCurrentStrafe) {}

  // public default void setProfiledMotionMagicTorque(double armTarget, double strafeTarget) {}

  // public default void stopArm() {}

  // public default void stopStrafe() {}

  public default void stop() {}

  // public default void setBrakeModeArm(boolean enabled) {}

  // public default void setBrakeModeStrafe(boolean enabled) {}

  public default void setBrakeMode(boolean enabled) {}

  // public default void setVoltage(double armVoltage, double strafeVoltage) {}

  // public default void setArmVoltage(double armVoltage) {}

  // public default void setStrafeVoltage(double strafeVoltage) {}

  public default void setVoltage(double voltage) {}

  // public default void resetStrafeEncoder() {}

  // public default void setClaw(boolean claw) {}
}

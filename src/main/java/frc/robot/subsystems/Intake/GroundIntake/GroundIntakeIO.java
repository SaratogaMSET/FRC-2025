package frc.robot.subsystems.Intake.GroundIntake;

import org.littletonrobotics.junction.AutoLog;

public interface GroundIntakeIO {
  @AutoLog
  class GroundIntakeIOInputs {
    public double groundIntakeRad;
    public double groundIntakeRadPerSec;

    public double groundIntakeVoltage = 0.0;
    public double groundIntakeTorqueCurrent = 0.0;
    public double groundIntakeSupplyCurrent = 0.0;

    public double groundIntakeTemp;
    public boolean motorConnected;
    public boolean encoderConnected;
  }

  public default void updateInputs(GroundIntakeIOInputs inputs) {}

  public default void setVoltage(double voltage) {}

  public default void setPositionVoltage(double target, double additionalVoltage) {}

  public default void setPositionVoltage(double target) {}

  public default void setProfiledMotionMagic(double target, double additionalVoltage) {}

  public default void setProfiledMotionMagic(double target) {}

  public default void setBrakeMode(boolean enabled) {}

  public default void stop() {}
}

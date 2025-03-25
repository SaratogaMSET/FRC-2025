package frc.robot.subsystems.Hang;

import org.littletonrobotics.junction.AutoLog;

public interface HangIO {
  @AutoLog
  class ClimbIOInputs {
    public double climbRad;
    public double climbRadPerSec;

    public double climbVoltage = 0.0;
    public double climbTorqueCurrent = 0.0;
    public double climbSupplyCurrent = 0.0;

    public double climbTemp;
  }

  public default void updateInputs(ClimbIOInputs inputs) {}

  public default void setMotionMagicVoltage(double climbTarget, double additionalVoltageClimb) {}

  public default void setMotionMagicVoltage(double climbTarget) {}

  public default void stop() {}

  public default void setBrakeMode(boolean enabled) {}

  public default void setVoltage(double voltage) {}
}

package frc.robot.subsystems.Coral.Strafe;

import org.littletonrobotics.junction.AutoLog;

public interface StrafeIO {
  @AutoLog
  class StrafeIOInputs {
    public double meters;
    public double metersPerSec;

    public double voltage = 0.0;
    public double torqueCurrent = 0.0;
    public double supplyCurrent = 0.0;
    public double closedLoopReference = 0.0;

    public double temp;
    public boolean inductionSensor;
    public boolean connected;
  }

  public default void updateInputs(StrafeIOInputs inputs) {}

  public default void setMotionMagicVoltage(double target, double additionalVoltage) {}

  public default void stop() {}

  public default void setVoltage(double voltage) {}

  public default void resetEncoder() {}

  /**
   * @param position rotations
   */
  public default void setEncoder(double position) {}

  public default void setBrakeMode(boolean enabled) {}
}

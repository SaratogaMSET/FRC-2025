package frc.robot.subsystems.AlgaePivot;

import org.littletonrobotics.junction.AutoLog;

public interface AlgaePivotIO {
  @AutoLog
  public static class AlgaePivotIOInputs {
    public double currentAngleDegrees = 0.0;
    public double currentVelocityDegreesPerSecond = 0.0;

    public double currentAngleRadians = 0.0;
    public double currentVelocityRadiansPerSecond = 0.0;

    public double pivotVoltage = 0.0;
    public double pivotCurrent = 0.0;
  }

  public default void updateAlgaePivotInputs(AlgaePivotIOInputs inputs) {}

  public default void setProfiled(double target, double additionalVoltage) {}

  public default void setVoltage(double voltage) {}

  public default void setProfiledMotionMagic(double target, double additionalVoltage) {}

  public default void setProfiledMotionMagic(double target) {}
}

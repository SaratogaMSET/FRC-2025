package frc.robot.subsystems.Algae.AlgaePivot;

import org.littletonrobotics.junction.AutoLog;

public interface AlgaePivotIO {
  @AutoLog
  public static class AlgaePivotIOInputs {
    public double currentAngleRad = 0.0;
    public double velocityRadPerSec = 0.0; // radians per sec
    public double volts = 0.0;
    public double currentAmps = 0.0;

    public boolean inShootingPosition = false;
  }

  /* updates the set of loggable inputs */
  public default void updateAlgaePivotInputs(AlgaePivotIOInputs inputs) {}

  /*sets the voltage of the pivot motor */
  public default void setVoltage(double volts) {}

  public default void setProfiledMotionMagic(double target, double additionalVoltage) {}

  public default void setProfiledMotionMagic(double target) {}
}

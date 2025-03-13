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
    public double closedLoopReference = 0.0;

    public double armTemp;
    public boolean motorConnected;
    public boolean encoderConnected;
  }

  public default void updateInputs(ArmIOInputs inputs) {}

  public default void setMotionMagicVoltage(double armTarget, double additionalVoltageArm) {}

  public default void setMotionMagicVoltage(double armTarget) {}

  public default void setMotionMagicVoltageSlow(double armTarget, double additionalVoltageArm) {}

  public default void setMotionMagicVoltageSlow(double armTarget) {}

  public default void stop() {}

  public default void setBrakeMode(boolean enabled) {}

  public default void setVoltage(double voltage) {}
}

package frc.robot.subsystems.Elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
  @AutoLog
  public static class ElevatorIOInputs {
    double positionMeters;
    double velocityMetersPerSec;
    double appliedVolts;
    double torqueCurrentAmps;
    double supplyCurrentAmps;
    double tempCelsius;
    double followerAppliedVolts;
    double followerTorqueCurrentAmps;
    double followerSupplyCurrentAmps;
    double followerTempCelsius;
    boolean masterConnected;
    boolean followerConnected;
    boolean encoderConnected;
  }

  public default void updateInputs(ElevatorIOInputs inputs) {}

  // public default void setProfiledMotionMagicTorque(double desiredPositionMeters) {}

  // public default void setProfiledMotionMagicTorque(
  //     double desiredPositionMeters, double additionalCurrent) {}

  public default void setProfiledMotionMagicVoltage(
      double desiredPositionMeters, double additionalVoltage) {}

  public default void setProfiledMotionMagicVoltage(double desiredPositionMeters) {}

  public default void setVoltage(double voltage) {}

  public default void setTorqueAmps(double current) {}

  public default void resetEncoder() {}

  public default void stop() {}

  public default void setBrakeMode(boolean enabled) {}
}

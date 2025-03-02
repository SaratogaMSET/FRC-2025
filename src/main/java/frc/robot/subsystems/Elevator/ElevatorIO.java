package frc.robot.subsystems.Elevator;

import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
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

    public Value gearboxPistonValue;
  }

  public default void updateInputs(ElevatorIOInputs inputs) {}

  public default void setProfiledMotionMagicTorque(double desiredPositionMeters) {}

  public default void setProfiledMotionMagicTorque(
      double desiredPositionMeters, double additionalVoltage) {}

  public default void setVoltage(double voltage) {}

  public default void resetLeftEncoder() {}

  public default void resetRightEncoder() {}

  public default void setGearboxPistonState(Value condition) {}
}

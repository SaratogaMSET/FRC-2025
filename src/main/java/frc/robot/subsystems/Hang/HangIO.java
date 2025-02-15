package frc.robot.subsystems.Hang;

import org.littletonrobotics.junction.AutoLog;

import com.fasterxml.jackson.annotation.JacksonInject.Value;

public interface HangIO {
  @AutoLog
  class HangIOInputs {
    public double hangRad;
    public double hangRadPerSec;

    public double hangVoltage = 0.0;
    public double hangCurrent = 0.0;

    public edu.wpi.first.wpilibj.DoubleSolenoid.Value gearboxPistonValue;
  }

  public default void updateInputs(HangIOInputs inputs) {}

  public default void setVoltage(double voltage) {}

  public default void setAngle(double angle, double velocity) {}

  public default void setProfiled(double target, double FF) {}

  public default void setGearboxPistonState(Value value) {}

}


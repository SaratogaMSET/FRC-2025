package frc.robot.subsystems.Intake.GroundIntake;

import org.littletonrobotics.junction.AutoLog;

public interface GroundIntakeIO {
  @AutoLog
  class GroundIntakeIOInputs {
    public double groundIntakeRad;
    public double groundIntakeRadPerSec;

    public double groundIntakeVoltage = 0.0;
    public double groundIntakeCurrent = 0.0;

    public double groundIntakeTemp;
  }

  public default void updateInputs(GroundIntakeIOInputs inputs) {}

  public default void setVoltage(double voltage) {}

  public default void setProfiled(double target, double additionalVoltage) {}

  public default void setProfiled(double target) {}
}

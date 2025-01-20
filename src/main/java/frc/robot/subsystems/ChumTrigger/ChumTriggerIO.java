package frc.robot.subsystems.ChumTrigger;

import org.littletonrobotics.junction.AutoLog;

public interface ChumTriggerIO {
  @AutoLog
  class ChumTriggerIOInputs {
    public double groundIntakeRad;
    public double groundIntakeRadPerSec;
    public double groundIntakeVoltage = 0.0;
    public double groundIntakeCurrent = 0.0;
    public double groundIntakeTemp;
  }

  public default void updateInputs(ChumTriggerIOInputs inputs) {}

  public default void setVoltage() {}
}

package frc.robot.subsystems.Intake.Roller;

import org.littletonrobotics.junction.AutoLog;

public interface RollerIO {
  @AutoLog
  public static class RollerIOInputs {
    public double lowerTemp = 0.0;
    public double upperTemp = 0.0;
    public double lowerVoltage = 0.0;
    public double upperVoltage = 0.0;
    public double upperCurrent = 0.0;
    public boolean groundIntakeIR = false;
    public double mickeyMouseRads = 0.0; // TODO: I'll think about this. Is this
  }

  public default void updateInputs(RollerIOInputs inputs) {}

  public default void setLowerVoltage(double voltage) {}

  public default void setUpperVoltage(double voltage) {}
}

package frc.robot.subsystems.AlgaePivot;

import org.littletonrobotics.junction.AutoLog;

public interface AlgaePivotIO {
  @AutoLog
  public static class AlgaePivotIOInputs {
    public double currentAngleDegrees = 0.0;
    public double currentVelocityDegreesPerSecond = 0.0;
    public double voltage = 0.0; // Add current, stator and supply
  }

  public default void updateAlgaePivotInputs(AlgaePivotIOInputs inputs) {}

  public AlgaePivotState.InputState getAlgaePivotState();

  public void setVoltageState(AlgaePivotState.OutputState output);
}

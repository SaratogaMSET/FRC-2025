package frc.robot.subsystems.AlgaeArm;

import org.littletonrobotics.junction.AutoLog;

public interface ArmIO {
  @AutoLog
  public static class ArmIOInputs {
    public double currentAngleDegrees = 0.0;
    public double currentVelocityDegreesPerSecond = 0.0;
    public double voltage = 0.0; // Add current, stator and supply
  }

  public default void updateArmInputs(ArmIOInputs inputs) {}

  public ArmState.InputState getArmState();

  public void setState(ArmState.OutputState output);
}

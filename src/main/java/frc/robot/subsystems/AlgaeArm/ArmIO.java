package frc.robot.subsystems.AlgaeArm;

import org.littletonrobotics.junction.AutoLog;

public interface ArmIO {
  @AutoLog
  public static class ArmIOInputs {
    public double currentAngleRadians = 0.0;
    public double currentVelocityRadiansPerSecond = 0.0;
    public double voltage = 0.0;
  }

  public default void updateArmInputs(ArmIOInputs inputs) {}

  public ArmState.InputState getArmState();

  public void setState(ArmState.OutputState output);
}

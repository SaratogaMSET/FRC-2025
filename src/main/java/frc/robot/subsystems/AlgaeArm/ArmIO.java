package frc.robot.subsystems.AlgaeArm;

import org.littletonrobotics.junction.AutoLog;

public interface ArmIO {
  @AutoLog
  public static class ArmIOInputs {
    public double currentAngleDegrees = 0.0;
    public double currentVelocityDegreesPerSecond = 0.0;
    public double voltage = 0.0;
  }
  // @AutoLog
  // public static class LowerArmIOInputs {
  //   public double lowerCurrentAngleDegrees = 0.0;
  //   public double lowerCurrentVelocityDegreesPerSecond = 0.0;
  //   public double lowerVoltage = 0.0;
  // }

  // @AutoLog
  // public static class UpperArmIOInputs {
  //   public double upperCurrentAngleDegrees = 0.0;
  //   public double upperCurrentVelocityDegreesPerSecond = 0.0;
  //   public double upperVoltage = 0.0;
  // }

  // @AutoLog
  // public static class HandIOInputs {
  //   public double handCurrentAngleDegrees = 0.0;
  //   public double handCurrentVelocityDegreesPerSecond = 0.0;
  //   public double handVoltage = 0.0;
  // }

  // public default void updateLowerArmInputs(LowerArmIOInputs inputs) {}

  // public default void updateUpperArmInputs(UpperArmIOInputs inputs) {}

  // public default void updateHandInputs(HandIOInputs inputs) {}

  public default void updateArmInputs(ArmIOInputs inputs) {}

  // public ArmState.InputState.upperInputState getUpperState();

  // public ArmState.InputState.lowerInputState getLowerState();

  // public ArmState.InputState.handInputState getHandState();

  public ArmState.InputState getArmState();

  public void setState(ArmState.OutputState output);
}

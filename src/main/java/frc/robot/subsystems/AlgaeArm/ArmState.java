package frc.robot.subsystems.AlgaeArm;

import java.util.Optional;

public class ArmState {
  public record InputState() {
    public record lowerInputState(
        double lowerCurrentAngleDegrees, double lowerCurrentVelocityDegreesPerSecond) {}

    public record upperInputState(
        double upperCurrentAngleDegrees, double upperCurrentVelocityDegreesPerSecond) {}

    public record handInputState(
        double handCurrentAngleDegrees, double handCurrentVelocityDegreesPerSecond) {}
  }

  public record OutputState(
      Optional<Double> lowerVoltage, Optional<Double> upperVoltage, Optional<Double> handVoltage) {}

  public record GoalState(double lowerPosition, double upperPosition, double handPosition) {}
}

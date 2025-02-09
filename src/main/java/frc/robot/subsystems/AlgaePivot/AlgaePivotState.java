package frc.robot.subsystems.AlgaePivot;

import java.util.Optional;

public class AlgaePivotState {
  public record InputState(double currentAngleDegrees, double currentVelocityDegreesPerSecond) {}

  public record OutputState(Optional<Double> voltage) {}

  public record GoalState(double position) {}
}

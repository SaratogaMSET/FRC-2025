package frc.robot.subsystems.AlgaeArm;

import java.util.Optional;

public class ArmState {
  public record InputState(double currentAngleRadians, double currentVelocityRadiansPerSecond) {}

  public record OutputState(Optional<Double> voltage) {}

  public record GoalState(double position) {}
}

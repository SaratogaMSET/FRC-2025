package frc.robot.subsystems.AlgaeClaw;

import java.util.Optional;

public class ClawStates {
  public record InputState(double currentVelocityDegreesPerSecond, boolean currentlyIntaking, boolean currentlyExtaking) {}

  public record OutputState(Optional<Double> voltage) {}

  public record GoalState(double velocity, boolean intaking, boolean extaking) {}
}

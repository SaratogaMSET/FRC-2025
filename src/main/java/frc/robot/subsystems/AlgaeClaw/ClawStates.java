package frc.robot.subsystems.AlgaeClaw;

import java.util.Optional;

public class ClawStates {
  public record InputState(
      double currentRPM, boolean currentlyIntaking, boolean currentlyExtaking) {}

  public record OutputState(Optional<Double> voltage) {}

  public record GoalState(double targetRPM, boolean intaking, boolean extaking) {}
}

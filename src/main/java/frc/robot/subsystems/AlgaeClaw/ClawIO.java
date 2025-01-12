package frc.robot.subsystems.AlgaeClaw;

public interface ClawIO {
  public ClawStates.InputState getState();

  public void setState(ClawStates.OutputState output);
}

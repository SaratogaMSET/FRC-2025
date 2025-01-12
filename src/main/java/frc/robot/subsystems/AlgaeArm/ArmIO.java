package frc.robot.subsystems.AlgaeArm;

public interface ArmIO {
  public ArmState.InputState.upperInputState getUpperState();

  public ArmState.InputState.lowerInputState getLowerState();

  public ArmState.InputState.handInputState getHandState();

  public void setState(ArmState.OutputState output);
}

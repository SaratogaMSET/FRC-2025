package frc.robot.subsystems.Arm;

public interface ArmIO {
    public ArmState.InputState.upperInputState getUpperState();
    public ArmState.InputState.lowerInputState getLowerState();
    public void setState (ArmState.OutputState output);
    
    
}

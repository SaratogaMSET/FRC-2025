package frc.robot.subsystems.Claw;

public interface ClawIO {
    public ClawStates.InputState getState();
    public void setState (ClawStates.OutputState output);
    

    
}
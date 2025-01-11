package frc.robot.subsystems.Claw;

import java.util.Optional;

public class ClawStates {
    public record InputState( 
        double currentVelocityDegreesPerSecond,
        boolean currentIntaking
    ){}

    public record OutputState(
            Optional <Double> voltage
    ){}

    public record GoalState(
        double velocity,
        boolean intaking
    ) {}
}

package frc.robot.subsystems.Arm;

import java.util.Optional;

public class ArmState {
    public record InputState(){
        public record lowerInputState(
            double lowerCurrentAngleDegrees, 
            double lowerCurrentVelocityDegreesPerSecond
            ) {}

        public record upperInputState(
            double upperCurrentAngleDegrees, 
            double upperCurrentVelocityDegreesPerSecond
            ) {}
    }

    public record OutputState(
            Optional <Double> lowerVoltage,
            Optional <Double> upperVoltage
        ){}

    public record GoalState(
        double lowerPosition,
        double upperPosition
    ) {}
    
}

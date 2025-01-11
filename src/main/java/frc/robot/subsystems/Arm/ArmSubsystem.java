package frc.robot.subsystems.Arm;

//needs to take lower and upper arm as a parameter have a default state, fix stator machine

import java.util.Optional;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Arm.LowerArm;
import frc.robot.Constants.Arm.UpperArm;

public class ArmSubsystem extends SubsystemBase {

    private final ArmIO lowerArmIO;
    private final ArmIO upperArmIO;

    private final ProfiledPIDController lowerController;
    private final ArmFeedforward lowerff;
    private final ProfiledPIDController upperController;
    private final ArmFeedforward upperff;

    private ArmState.InputState.lowerInputState lowerCurrentState;
    private ArmState.InputState.upperInputState upperCurrentState;

    private ArmState.GoalState goal = new ArmState.GoalState(LowerArm.defaultGoalStateDegree, UpperArm.defaultGoalStateDegree);

    public ArmSubsystem(ArmIO lowerArmIO, ArmIO upperArmIO){
        this.lowerArmIO = lowerArmIO;
        this.upperArmIO = upperArmIO;

        this.lowerController = new ProfiledPIDController(0.001, 0, 0, new Constraints (100, 100));
        this.lowerff = new ArmFeedforward (0, 2.6057, 0);

        this.upperController = new ProfiledPIDController(0.001, 0, 0, new Constraints (100, 100));
        this.upperff = new ArmFeedforward (0, 2.6057, 0);
    }

    @Override
    public void periodic() {
        if(DriverStation.isEnabled()){
            lowerCurrentState = this.lowerArmIO.getLowerState();
            upperCurrentState = this.upperArmIO.getUpperState();

            double lowerEffort = this.lowerController.calculate (lowerCurrentState.lowerCurrentAngleDegrees(), goal.lowerPosition());
            double lowerfeedforward = this.lowerff.calculate(
                Units.degreesToRadians(lowerCurrentState.lowerCurrentAngleDegrees()), 
                Units.degreesToRadians(lowerCurrentState.lowerCurrentVelocityDegreesPerSecond())
            );

            double upperEffort = this.upperController.calculate (upperCurrentState.upperCurrentAngleDegrees(), goal.upperPosition());
            double upperfeedforward = this.upperff.calculate(
                Units.degreesToRadians(upperCurrentState.upperCurrentAngleDegrees()), 
                Units.degreesToRadians(upperCurrentState.upperCurrentVelocityDegreesPerSecond())
            );

            lowerEffort += lowerfeedforward;
            upperEffort += upperfeedforward;

            this.lowerArmIO.setState(
                new ArmState.OutputState(Optional.of(lowerEffort), Optional.of(upperEffort))
            );


        }
    }

    public ArmState.InputState.lowerInputState getLowerState() {
        return this.lowerCurrentState;
    }

    public ArmState.InputState.upperInputState getUpperState() {
        return this.upperCurrentState;
    }

    public Command setArmPosition(double lowerDegrees, double upperDegrees){
        return new InstantCommand(() -> this.goal = new ArmState.GoalState(lowerDegrees, upperDegrees));
    }
    
}

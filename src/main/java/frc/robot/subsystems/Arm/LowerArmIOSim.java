package frc.robot.subsystems.Arm;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.Arm;
import frc.robot.Constants.Arm.LowerArm;
import frc.robot.subsystems.Arm.ArmState.OutputState;
import frc.robot.subsystems.Arm.ArmState.InputState.lowerInputState;
import frc.robot.subsystems.Arm.ArmState.InputState.upperInputState;

public class LowerArmIOSim implements ArmIO{

    private final SingleJointedArmSim sim = new SingleJointedArmSim(
        DCMotor.getFalcon500 (1), 
        Arm.gearRatio, 
        SingleJointedArmSim.estimateMOI(Units.inchesToMeters(LowerArm.legnth), Units.lbsToKilograms(LowerArm.mass)),
        Units.inchesToMeters(LowerArm.legnth), 
        Units.degreesToRadians(LowerArm.minAngleDegrees),
        Units.degreesToRadians(LowerArm.maxAngleDegrees),
        true,
        Units.degreesToRadians(LowerArm.startingAngleDegrees)
    );

    @Override
    public lowerInputState getLowerState() {
        sim.update(0.02);
        return new ArmState.InputState.lowerInputState(
            Units.radiansToDegrees(sim.getAngleRads()), 
            Units.radiansToDegrees(sim.getVelocityRadPerSec())
        );
    }

    @Override
    public upperInputState getUpperState() {
        return null;
    }

    @Override
    public void setState(OutputState output) {
        output.lowerVoltage().ifPresent((volts) -> {
            sim.setInputVoltage(volts);
        });
    }
    
}

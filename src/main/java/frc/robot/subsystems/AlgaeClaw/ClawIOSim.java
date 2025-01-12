package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants.Claw;
import frc.robot.subsystems.AlgaeClaw.ClawStates.InputState;
import frc.robot.subsystems.AlgaeClaw.ClawStates.OutputState;

public class ClawIOSim implements ClawIO {
    FlywheelSim clawSim =
      new FlywheelSim(
        LinearSystemId.createFlywheelSystem(DCMotor.getFalcon500(2), Claw.clawMOI, Claw.clawGearing), 
        DCMotor.getFalcon500(2), 
        0);

    @Override
    public InputState getState() {
        clawSim.update(0.02);
        boolean currentlyIntaking = false;
        boolean currentlyExtaking = false;
        if (clawSim.getAngularVelocityRadPerSec()>0){
            currentlyIntaking = true;
        }
        if (clawSim.getAngularVelocityRadPerSec() < 0){
            currentlyExtaking = false;
        }
        return new ClawStates.InputState(
            Units.radiansToDegrees(
                Units.radiansToDegrees(clawSim.getAngularVelocityRadPerSec())),
                currentlyIntaking,
                currentlyExtaking
                );
    }

    @Override
    public void setState(OutputState output) {
        output
        .voltage()
        .ifPresent(
            (volts) -> {
              clawSim.setInputVoltage(volts);
            });
    }

}

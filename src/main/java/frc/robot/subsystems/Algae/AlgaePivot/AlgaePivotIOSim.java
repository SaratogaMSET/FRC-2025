package frc.robot.subsystems.Algae.AlgaePivot;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.AlgaeConstants.AlgaePivot;


public class AlgaePivotIOSim implements AlgaePivotIO{
    public double voltage = 0.0;
    private final SingleJointedArmSim pivotSim = new SingleJointedArmSim(
        DCMotor.getFalcon500(1),
        AlgaePivot.GEAR_RATIO,
        SingleJointedArmSim.estimateMOI(Units.inchesToMeters(AlgaePivot.LENGTH), Units.lbsToKilograms(AlgaePivot.MASS)),
        Units.inchesToMeters(AlgaePivot.LENGTH),
        AlgaePivot.MIN_ANGLE_RADIANS,
        AlgaePivot.MAX_ANGLE_RADIANS,
        true,
        0
    );

    @Override
    public void updateAlgaePivotInputs(AlgaePivotIOInputs inputs){
        pivotSim.update(0.02);
        
        inputs.volts = voltage;
        inputs.currentAngleRad = pivotSim.getAngleRads();
        inputs.velocityRadPerSec = pivotSim.getVelocityRadPerSec(); //radians per sec
        
        inputs.currentAmps = pivotSim.getCurrentDrawAmps();

        inputs.inShootingPosition = false; //TODO: add shooting function
    }

    @Override
    public void setVoltage(double volts){
        voltage = volts;
        pivotSim.setInputVoltage(volts);
    }
}
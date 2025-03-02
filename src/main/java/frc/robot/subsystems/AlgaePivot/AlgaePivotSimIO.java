package frc.robot.subsystems.AlgaePivot;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.AlgaePivot;

public class AlgaePivotSimIO implements AlgaePivotIO {
  private double voltage = 0;
  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          AlgaePivot.GEAR_RATIO,
          SingleJointedArmSim.estimateMOI(
              Units.inchesToMeters(AlgaePivot.LEGNTH), Units.lbsToKilograms(AlgaePivot.MASS)),
          Units.inchesToMeters(AlgaePivot.LEGNTH),
          AlgaePivot.MIN_ANGLE_RADIANS,
          AlgaePivot.MAX_ANGLE_RADIANS,
          true,
          0 // AlgaePivot.STARTING_ANGLE_RADIANS
          );

  @Override
  public void updateAlgaePivotInputs(AlgaePivotIOInputs inputs) {
    sim.update(0.02);
    inputs.currentAngleDegrees = Units.radiansToDegrees(sim.getAngleRads());
    inputs.currentVelocityDegreesPerSecond =
        Units.rotationsToDegrees(
            Units.radiansPerSecondToRotationsPerMinute(sim.getVelocityRadPerSec()));
    inputs.pivotCurrent = sim.getCurrentDrawAmps();
    inputs.pivotVoltage = voltage;

    inputs.currentAngleRadians = sim.getAngleRads();
    inputs.currentVelocityRadiansPerSecond = sim.getVelocityRadPerSec();
  }

  @Override
  public void setVoltage(double volts) {
    voltage = volts;
    sim.setInputVoltage(volts);
  }
}

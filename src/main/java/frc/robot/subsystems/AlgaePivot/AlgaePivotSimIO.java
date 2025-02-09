package frc.robot.subsystems.AlgaePivot;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.AlgaePivot;
import frc.robot.subsystems.AlgaePivot.AlgaePivotState.OutputState;

public class AlgaePivotSimIO implements AlgaePivotIO {

  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          AlgaePivot.GEAR_RATIO,
          SingleJointedArmSim.estimateMOI(
              Units.inchesToMeters(AlgaePivot.LEGNTH), Units.lbsToKilograms(AlgaePivot.MASS)),
          Units.inchesToMeters(AlgaePivot.LEGNTH),
          Units.degreesToRadians(AlgaePivot.MIN_ANGLE_DEGREES),
          Units.degreesToRadians(AlgaePivot.MAX_ANGLE_DEGREES),
          true,
          Units.degreesToRadians(AlgaePivot.STARTING_ANGLE_DEGREES));

  @Override
  public void updateAlgaePivotInputs(AlgaePivotIOInputs inputs) {
    sim.update(0.02);
    inputs.currentAngleDegrees = Units.radiansToDegrees(sim.getAngleRads());
    inputs.currentVelocityDegreesPerSecond =
        Units.rotationsToDegrees(
            Units.radiansPerSecondToRotationsPerMinute(sim.getVelocityRadPerSec()));
    inputs.voltage = sim.getCurrentDrawAmps();
  }

  @Override
  public AlgaePivotState.InputState getAlgaePivotState() {
    sim.update(0.02);
    return new AlgaePivotState.InputState(
        Units.radiansToDegrees(sim.getAngleRads()),
        Units.radiansToDegrees(sim.getVelocityRadPerSec()));
  }

  @Override
  public void setVoltageState(OutputState output) {
    output
        .voltage()
        .ifPresent(
            (volts) -> {
              sim.setInputVoltage(volts);
            });
  }
}

package frc.robot.subsystems.AlgaeArm;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.Arm;
import frc.robot.subsystems.AlgaeArm.ArmState.OutputState;

public class ArmSimIO implements ArmIO {

  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          Arm.GEAR_RATIO,
          SingleJointedArmSim.estimateMOI(
              Units.inchesToMeters(Arm.LEGNTH), Units.lbsToKilograms(Arm.MASS)),
          Units.inchesToMeters(Arm.LEGNTH),
          Units.degreesToRadians(Arm.MIN_ANGLE_DEGREES),
          Units.degreesToRadians(Arm.MAX_ANGLE_DEGREES),
          true,
          Units.degreesToRadians(Arm.STARTING_ANGLE_DEGREES));

  @Override
  public void updateArmInputs(ArmIOInputs inputs) {
    sim.update(0.02);
    inputs.currentAngleDegrees = Units.radiansToDegrees(sim.getAngleRads());
    inputs.currentVelocityDegreesPerSecond =
        Units.rotationsToDegrees(
            Units.radiansPerSecondToRotationsPerMinute(sim.getVelocityRadPerSec()));
    inputs.voltage = sim.getCurrentDrawAmps();
  }

  @Override
  public ArmState.InputState getArmState() {
    sim.update(0.02);
    return new ArmState.InputState(
        Units.radiansToDegrees(sim.getAngleRads()),
        Units.radiansToDegrees(sim.getVelocityRadPerSec()));
  }

  @Override
  public void setState(OutputState output) {
    output
        .voltage()
        .ifPresent(
            (volts) -> {
              sim.setInputVoltage(volts);
            });
  }
}

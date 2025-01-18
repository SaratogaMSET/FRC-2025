package frc.robot.subsystems.AlgaeArm;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.Arm;
import frc.robot.Constants.Arm.UpperArm;
import frc.robot.subsystems.AlgaeArm.ArmState.InputState.handInputState;
import frc.robot.subsystems.AlgaeArm.ArmState.InputState.lowerInputState;
import frc.robot.subsystems.AlgaeArm.ArmState.InputState.upperInputState;
import frc.robot.subsystems.AlgaeArm.ArmState.OutputState;

public class UpperArmIOSim implements ArmIO {

  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          Arm.gearRatio,
          SingleJointedArmSim.estimateMOI(
              Units.inchesToMeters(UpperArm.legnth), Units.lbsToKilograms(UpperArm.mass)),
          Units.inchesToMeters(UpperArm.legnth),
          Units.degreesToRadians(UpperArm.minAngleDegrees),
          Units.degreesToRadians(UpperArm.maxAngleDegrees),
          true,
          Units.degreesToRadians(UpperArm.startingAngleDegrees));

  @Override
  public void updateUpperArmInputs(UpperArmIOInputs inputs) {
    sim.update(0.02);
    inputs.upperCurrentAngleDegrees = Units.radiansToDegrees(sim.getAngleRads());
    inputs.upperCurrentVelocityDegreesPerSecond =
        Units.rotationsToDegrees(
            Units.radiansPerSecondToRotationsPerMinute(sim.getVelocityRadPerSec()));
    inputs.upperVoltage = sim.getCurrentDrawAmps();
  }

  @Override
  public upperInputState getUpperState() {
    sim.update(0.02);
    return new ArmState.InputState.upperInputState(
        Units.radiansToDegrees(sim.getAngleRads()),
        Units.radiansToDegrees(sim.getVelocityRadPerSec()));
  }

  @Override
  public lowerInputState getLowerState() {
    return null;
  }

  @Override
  public handInputState getHandState() {
    return null;
  }

  @Override
  public void setState(OutputState output) {
    output
        .upperVoltage()
        .ifPresent(
            (volts) -> {
              sim.setInputVoltage(volts);
            });
  }
}

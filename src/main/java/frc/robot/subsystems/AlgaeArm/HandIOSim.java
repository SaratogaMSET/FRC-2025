package frc.robot.subsystems.AlgaeArm;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.Arm;
import frc.robot.Constants.Arm.Hand;
import frc.robot.subsystems.AlgaeArm.ArmState.InputState.handInputState;
import frc.robot.subsystems.AlgaeArm.ArmState.InputState.lowerInputState;
import frc.robot.subsystems.AlgaeArm.ArmState.InputState.upperInputState;
import frc.robot.subsystems.AlgaeArm.ArmState.OutputState;

public class HandIOSim implements ArmIO {
  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          Arm.GEAR_RATIO,
          SingleJointedArmSim.estimateMOI(
              Units.inchesToMeters(Hand.LENGTH), Units.lbsToKilograms(Hand.MASS)),
          Units.inchesToMeters(Hand.LENGTH),
          Units.degreesToRadians(Hand.MIN_ANGLE_DEGREES),
          Units.degreesToRadians(Hand.MAX_ANGLE_DEGREES),
          true,
          Units.degreesToRadians(Hand.STARTING_ANGLE_DEGREES));

  @Override
  public void updateHandInputs(HandIOInputs inputs) {
    sim.update(0.02);
    inputs.handCurrentAngleDegrees = Units.radiansToDegrees(sim.getAngleRads());
    inputs.handCurrentVelocityDegreesPerSecond =
        Units.rotationsToDegrees(
            Units.radiansPerSecondToRotationsPerMinute(sim.getVelocityRadPerSec()));
    inputs.handVoltage = sim.getCurrentDrawAmps();
  }

  @Override
  public handInputState getHandState() {
    sim.update(0.02);
    return new ArmState.InputState.handInputState(
        Units.radiansToDegrees(sim.getAngleRads()),
        Units.radiansToDegrees(sim.getVelocityRadPerSec()));
  }

  @Override
  public upperInputState getUpperState() {
    return null;
  }

  @Override
  public lowerInputState getLowerState() {
    return null;
  }

  @Override
  public void setState(OutputState output) {
    output
        .lowerVoltage()
        .ifPresent(
            (volts) -> {
              sim.setInputVoltage(volts);
            });
  }
}

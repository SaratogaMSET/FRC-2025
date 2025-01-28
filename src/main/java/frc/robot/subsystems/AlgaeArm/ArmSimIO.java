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
          SingleJointedArmSim.estimateMOI(Arm.LEGNTH, Units.lbsToKilograms(Arm.MASS)),
          Arm.LEGNTH,
          Arm.MIN_ANGLE_RADIANS,
          Arm.MAX_ANGLE_RADIANS,
          true,
          Arm.STARTING_ANGLE_RADIANS);

  @Override
  public void updateArmInputs(ArmIOInputs inputs) {
    sim.update(0.02);
    inputs.currentAngleRadians = sim.getAngleRads();
    inputs.currentVelocityRadiansPerSecond = sim.getVelocityRadPerSec();
    inputs.voltage = sim.getCurrentDrawAmps();
  }

  @Override
  public ArmState.InputState getArmState() {
    sim.update(0.02);
    return new ArmState.InputState(sim.getAngleRads(), sim.getVelocityRadPerSec());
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

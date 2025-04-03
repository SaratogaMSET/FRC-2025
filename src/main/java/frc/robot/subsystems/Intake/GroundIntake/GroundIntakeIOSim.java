package frc.robot.subsystems.Intake.GroundIntake;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.GroundIntakeConstants;

public class GroundIntakeIOSim implements GroundIntakeIO {
  SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          GroundIntakeConstants.K_MOTOR_GEARING,
          GroundIntakeConstants.JKG_METERS_SQUARED * 2,
          GroundIntakeConstants.ARM_LENGTH,
          GroundIntakeConstants.MIN_ANGLE,
          GroundIntakeConstants.MAX_ANGLE,
          true,
          Units.degreesToRadians(0));

  double groundIntakeVoltage = 0;

  public void updateInputs(GroundIntakeIOInputs inputs) {
    sim.update(0.02);
    inputs.groundIntakeRad = sim.getAngleRads();
    inputs.groundIntakeRadPerSec = sim.getVelocityRadPerSec();
    inputs.groundIntakeVoltage = groundIntakeVoltage;
    inputs.groundIntakeTorqueCurrent = sim.getCurrentDrawAmps();
    inputs.groundIntakeSupplyCurrent = sim.getCurrentDrawAmps();
  }

  @Override
  public void setVoltage(double voltage) {
    this.groundIntakeVoltage = voltage;
    sim.setInputVoltage(voltage);
  }

  @Override
  public void setPositionVoltage(double armTarget, double strafeTarget) {}
}

package frc.robot.subsystems.Arm;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;

public class ArmIOSim implements ArmIO {

  SingleJointedArmSim armSim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          CoralArmConstants.K_MOTOR_GEARING,
          CoralArmConstants.JKG_METERS_SQUARED,
          CoralArmConstants.ARM_LENGTH,
          CoralArmConstants.MIN_ANGLE,
          CoralArmConstants.MAX_ANGLE,
          true,
          Units.degreesToRadians(0));

  ElevatorSim strafeSim =
      new ElevatorSim(
          DCMotor.getFalcon500(1),
          CoralStrafeConstants.K_MOTOR_GEARING,
          CoralStrafeConstants.CARRIAGE_MASS_KG,
          CoralStrafeConstants.DRUM_RADIUS_METERS,
          CoralStrafeConstants.MIN_HEIGHT,
          CoralStrafeConstants.MAX_HEIGHT,
          false,
          0);

  boolean claw;

  public void updateInputs(ArmIOInputs inputs) {
    armSim.update(0.02);
    strafeSim.update(0.02);
    inputs.armRad = armSim.getAngleRads();
    inputs.armRadPerSec = armSim.getVelocityRadPerSec();
    inputs.armVoltage = armSim.getInput(0);
    inputs.armTorqueCurrent = armSim.getCurrentDrawAmps();
    inputs.armSupplyCurrent = armSim.getCurrentDrawAmps();
    inputs.strafeMeters = strafeSim.getPositionMeters();
    inputs.strafeMetersPerSec = strafeSim.getVelocityMetersPerSecond();
    inputs.strafeVoltage = strafeSim.getInput(0);
    inputs.strafeTorqueCurrent = strafeSim.getCurrentDrawAmps();
    inputs.strafeSupplyCurrent = strafeSim.getCurrentDrawAmps();
    inputs.claw = claw;
  }

  @Override
  public void setVoltage(double armVoltage, double strafeVoltage) {
    // setting voltage for simulation
    armSim.setInputVoltage(armVoltage);
    strafeSim.setInputVoltage(strafeVoltage);
  }

  @Override
  public void setClaw(boolean claw) {
    this.claw = claw;
  }

  @Override
  public void setArmVoltage(double armVoltage) {
    armSim.setInputVoltage(armVoltage);
  }

  @Override
  public void setStrafeVoltage(double strafeVoltage) {
    strafeSim.setInputVoltage(strafeVoltage);
  }
}

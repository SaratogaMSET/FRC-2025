package frc.robot.subsystems.Arm;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants.CoralArmConstants;
import frc.robot.Constants.CoralStrafeConstants;

public class ArmIOSim implements ArmIO {

  SingleJointedArmSim armSim =
      new SingleJointedArmSim(
          DCMotor.getFalcon500(1),
          CoralArmConstants.K_MOTOR_GEARING,
          CoralArmConstants.JKG_METERS_SQUARED,
          CoralArmConstants.ARM_LENGTH,
          Units.degreesToRadians(CoralArmConstants.MIN_ANGLE) - 1,
          Units.degreesToRadians(CoralArmConstants.MAX_ANGLE) + 1,
          false,
          Units.degreesToRadians(0));

  double armVoltage = 0;

  ElevatorSim strafeSim =
      new ElevatorSim(
          DCMotor.getFalcon500(1),
          CoralStrafeConstants.K_MOTOR_GEARING,
          CoralStrafeConstants.CARRIAGE_METERS_KG,
          CoralStrafeConstants.DRUM_RADIUS_METERS,
          CoralStrafeConstants.MIN_HEIGHT,
          CoralStrafeConstants.MAX_HEIGHT,
          false,
          0);

  double strafeVoltage = 0;

  boolean claw;

  public void updateInputs(ArmIOInputs inputs) {
    armSim.update(0.02);
    strafeSim.update(0.02);
    inputs.armRad = armSim.getAngleRads();
    inputs.armRadPerSec = armSim.getVelocityRadPerSec();
    inputs.armVoltage = armVoltage;
    inputs.armCurrent = armSim.getCurrentDrawAmps();
    inputs.strafeMeters = strafeSim.getPositionMeters();
    inputs.strafeMetersPerSec = strafeSim.getVelocityMetersPerSecond();
    inputs.strafeVoltage = strafeVoltage;
    inputs.strafeCurrent = strafeSim.getCurrentDrawAmps();
    inputs.claw = claw;
  }

  @Override
  public void setVoltage(double armVoltage, double strafeVoltage) {
    // setting voltage for simulation
    this.armVoltage = armVoltage;
    this.strafeVoltage = strafeVoltage;
    armSim.setInputVoltage(armVoltage);
    strafeSim.setInputVoltage(strafeVoltage);
  }

  @Override
  public void setProfiled(double armTarget, double strafeTarget) {}

  @Override
  public void setClaw(boolean claw) {
    this.claw = claw;
  }

  @Override
  public void setArmVoltage(double armVoltage) {
    this.armVoltage = armVoltage;
    armSim.setInputVoltage(armVoltage);
  }

  @Override
  public void setStrafeVoltage(double strafeVoltage) {
    this.strafeVoltage = strafeVoltage;
    strafeSim.setInputVoltage(strafeVoltage);
  }
}

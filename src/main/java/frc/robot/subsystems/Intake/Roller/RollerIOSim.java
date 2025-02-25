package frc.robot.subsystems.Intake.Roller;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants.RollerConstants;

public class RollerIOSim implements RollerIO {
  private FlywheelSim feederSim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(
              DCMotor.getKrakenX60(1),
              RollerConstants.FEEDER_JKG_METERS_SQUARED,
              RollerConstants.K_UPPER_MOTOR_GEARING),
          DCMotor.getKrakenX60(1));

  private FlywheelSim intakeSim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(
              DCMotor.getKrakenX60(1),
              RollerConstants.INTAKE_JKG_METERS_SQUARED,
              RollerConstants.K_LOWER_MOTOR_GEARING),
          DCMotor.getKrakenX60(1));

  public RollerIOSim() {}

  @Override
  public void updateInputs(RollerIOInputs inputs) {
    feederSim.update(0.02);

    inputs.intakeVoltage = intakeSim.getInputVoltage();
    inputs.intakeTorqueCurrent = intakeSim.getCurrentDrawAmps();
    inputs.feederVoltage = feederSim.getInputVoltage();
    inputs.feederTorqueCurrent = feederSim.getCurrentDrawAmps();

    inputs.angVelocityFeederRadsPerSec = feederSim.getAngularVelocityRadPerSec();
  }

  @Override
  public void setIntakeVoltage(double voltage) {
    intakeSim.setInputVoltage(voltage);
    ;
  }

  @Override
  public void setFeederVoltage(double voltage) {
    feederSim.setInputVoltage(voltage);
  }
}

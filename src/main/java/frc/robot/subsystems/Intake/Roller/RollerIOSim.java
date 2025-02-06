package frc.robot.subsystems.Intake.Roller;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants.RollerConstants;

public class RollerIOSim implements RollerIO {
  private double intakeVoltage = 0.0;
  private double feederVoltage = 0.0;

  private FlywheelSim feederSim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(
              DCMotor.getKrakenX60(1),
              RollerConstants.UPPER_MOTOR_JKG_METERS_SQUARED,
              RollerConstants.K_UPPER_MOTOR_GEARING),
          DCMotor.getKrakenX60(1));

  // private DCMotorSim feederSim =
  //     // TODO: Vibhu,  Sim these as FlywheelSim not DC motors
  //     // import edu.wpi.first.wpilibj.simulation.FlywheelSim;
  //     new DCMotorSim(
  //         LinearSystemId.createDCMotorSystem(
  //             DCMotor.getFalcon500(1),
  //             RollerConstants.UPPER_MOTOR_JKG_METERS_SQUARED,
  //             RollerConstants.K_UPPER_MOTOR_GEARING),
  //         DCMotor.getKrakenX60(1));

  public RollerIOSim() {}

  @Override
  public void updateInputs(RollerIOInputs inputs) {
    feederSim.update(0.02);

    inputs.intakeVoltage = intakeVoltage;
    inputs.feederVoltage = feederSim.getInputVoltage();
    inputs.feederCurrent = feederSim.getCurrentDrawAmps();

    inputs.angVelocityFeederRadsPerSec = feederSim.getAngularVelocityRadPerSec();
  }

  @Override
  public void setLowerVoltage(double voltage) {
    intakeVoltage = voltage;
  }

  @Override
  public void setUpperVoltage(double voltage) {
    feederVoltage = voltage;
    feederSim.setInputVoltage(voltage);
  }
}

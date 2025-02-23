package frc.robot.subsystems.Intake.Roller;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.DigitalInput;
import frc.robot.Constants.RollerConstants;

public class RollerIOReal implements RollerIO {
  TalonFX intake = new TalonFX(RollerConstants.K_INTAKE_MOTOR_PORT, "rio");
  TalonFX feeder = new TalonFX(RollerConstants.K_FEEDER_MOTOR_PORT, "rio");

  DigitalInput groundIntakeIR = new DigitalInput(RollerConstants.IR_GATE);
  TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
  TalonFXConfiguration feederConfig = new TalonFXConfiguration();

  public RollerIOReal() {
    intakeConfig.MotorOutput.DutyCycleNeutralDeadband = RollerConstants.NEUTRAL_VOLTAGE;
    intakeConfig.CurrentLimits.SupplyCurrentLimit = 40;
    intakeConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    intakeConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    intake.setControl(new StaticBrake());

    feederConfig.MotorOutput.DutyCycleNeutralDeadband = RollerConstants.NEUTRAL_VOLTAGE;
    feederConfig.CurrentLimits.SupplyCurrentLimit = 40;
    feederConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    feederConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    intake.getConfigurator().apply(intakeConfig);
    feeder.setControl(new StaticBrake());
    feeder.getConfigurator().apply(feederConfig);
  }

  @Override
  public void setIntakeVoltage(double voltage) {
    intake.setVoltage(voltage);
  }

  @Override
  public void setFeederVoltage(double voltage) {
    feeder.setVoltage(voltage);
  }

  public void setFeederMode(boolean brake) {
    if (brake) {
      feeder.setControl(new StaticBrake());
    } else {
      // TODO Fix this to be coast
      // feeder.setControl(new CoastOut());
    }
  }

  @Override
  public void updateInputs(RollerIOInputs inputs) {
    inputs.intakeVoltage = intake.getMotorVoltage().getValueAsDouble();
    inputs.feederVoltage = feeder.getMotorVoltage().getValueAsDouble();
    inputs.intakeCurrent = intake.getStatorCurrent().getValueAsDouble();
    inputs.feederCurrentStator = feeder.getStatorCurrent().getValueAsDouble();
    inputs.feederCurrentSupply = feeder.getSupplyCurrent().getValueAsDouble();
    inputs.groundIntakeIR = !groundIntakeIR.get();
  }

  @Override
  public void setIntakeMode(boolean brake) {
    if (brake) {
      feederConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    } else {
      feederConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    }
  }
}

package frc.robot.subsystems.Algae.AlgaeClaw;

import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import frc.robot.Constants;
import frc.robot.Constants.AlgaeConstants.AlgaeClaw;

public class AlgaeClawIOReal implements AlgaeClawIO {
    TalonFX motor = new TalonFX(AlgaeClaw.MOTOR_PORT, Constants.CAN_BUS);
    
    DigitalInput clawGate = new DigitalInput(AlgaeClaw.IR_GATE);

    private VoltageOut voltage = new VoltageOut(0.0).withEnableFOC(true);

    public void AlgaeClawRealIO () {
        TalonFXConfiguration generalConfig = new TalonFXConfiguration();
        MotorOutputConfigs motorConfig = new MotorOutputConfigs();
        ClosedLoopRampsConfigs voltageRampConfig = new ClosedLoopRampsConfigs();
        CurrentLimitsConfigs currentLimitConfig = new CurrentLimitsConfigs();

        // Sets the peak forward and reverse duty cycles to 1; motor can run at full forward and reverse
        // power
        motorConfig.withPeakForwardDutyCycle(1);
        motorConfig.withPeakReverseDutyCycle(1);

        // No dead zone where no power is applied when the input is near zero (high sensitivity)
        motorConfig.DutyCycleNeutralDeadband = 0.0;

        // motor will ramp its voltage over a 0.5 second period to avoid sudden power changes
        voltageRampConfig.withVoltageClosedLoopRampPeriod(0.5);

        currentLimitConfig.withStatorCurrentLimit(AlgaeClaw.STATOR_CURRENT_LIMIT);
        currentLimitConfig.withStatorCurrentLimitEnable(true);

        // Uses updated configs to set general config
        generalConfig.withMotorOutput(motorConfig);
        generalConfig.withClosedLoopRamps(voltageRampConfig);
        generalConfig.withCurrentLimits(currentLimitConfig);

        // has left and right motor use the updated general config
        motor.getConfigurator().apply(generalConfig);

        motor.setControl(new CoastOut());
    }

    @Override
  /** Updates input for the roller speed, and shooter & roller IR */
  public void updateInputs(AlgaeClawIOInputs inputs) {
    inputs.clawIR = clawGate.get();

    inputs.velocityRadPerSec = motor.getVelocity().getValueAsDouble();
    inputs.appliedVolts = motor.getMotorVoltage().getValueAsDouble();
    inputs.currentAmps = motor.getStatorCurrent().getValueAsDouble();

    inputs.hasAlgae = !clawGate.get();
  }

  @Override
  public void setVoltage (double Voltage) {
    motor.setControl(voltage.withOutput(Voltage));
  }

  @Override
  public boolean getBeamBreakState() {
    return clawGate.get();
  }
}
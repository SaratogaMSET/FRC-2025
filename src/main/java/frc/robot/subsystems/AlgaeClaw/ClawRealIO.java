package frc.robot.subsystems.AlgaeClaw;

import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import frc.robot.Constants;
import frc.robot.Constants.Claw;
import frc.robot.Constants.Claw.Pneumatics.Clamp;
import frc.robot.Constants.Claw.Pneumatics.Launch;

public class ClawRealIO implements ClawIO {
  TalonFX leftMotor = new TalonFX(Claw.Left.MOTOR_PORT, Constants.CANBus);

  TalonFX rightMotor = new TalonFX(Claw.Right.MOTOR_PORT, Constants.CANBus);

  DigitalInput clawGate = new DigitalInput(Claw.IR_GATE);
  //true = open circut = no game piece

  private VoltageOut leftVoltage = new VoltageOut(0.0).withEnableFOC(true);
  private VoltageOut rightVoltage = new VoltageOut(0.0).withEnableFOC(true);

  DoubleSolenoid clampPiston = new DoubleSolenoid(Clamp.MODULE, PneumaticsModuleType.REVPH, Clamp.FWD, Clamp.REV);
  DoubleSolenoid launchPiston = new DoubleSolenoid(Launch.MODULE, PneumaticsModuleType.REVPH, Launch.FWD, Launch.REV);


  public ClawRealIO() {
    //configuration for the Talon FX motor controllers
    TalonFXConfiguration generalConfig = new TalonFXConfiguration();
    MotorOutputConfigs motorConfig = new MotorOutputConfigs();
    ClosedLoopRampsConfigs voltageRampConfig = new ClosedLoopRampsConfigs();
    CurrentLimitsConfigs currentLimitConfig = new CurrentLimitsConfigs();

    //Sets the peak forward and reverse duty cycles to 1; motor can run at full forward and reverse power
    motorConfig.withPeakForwardDutyCycle(1);
    motorConfig.withPeakReverseDutyCycle(1);

    //No dead zone where no power is applied when the input is near zero (high sensitivity)
    motorConfig.DutyCycleNeutralDeadband = 0.0;

    //motor will ramp its voltage over a 0.5 second period to avoid sudden power changes
    voltageRampConfig.withVoltageClosedLoopRampPeriod(0.5);

    currentLimitConfig.withStatorCurrentLimit(Claw.STATOR_CURRENT_LIMIT);
    currentLimitConfig.withStatorCurrentLimitEnable(true);

    //Uses updated configs to set general config
    generalConfig.withMotorOutput(motorConfig);
    generalConfig.withClosedLoopRamps(voltageRampConfig);
    generalConfig.withCurrentLimits(currentLimitConfig);

    //has left and right motor use the updated general config
    leftMotor.getConfigurator().apply(generalConfig);
    rightMotor.getConfigurator().apply(generalConfig);

    leftMotor.setControl(new CoastOut());
    rightMotor.setControl(new CoastOut());
  }

  @Override
  /** Updates input for the roller speed, and shooter & roller IR */
  public void updateInputs(ClawIOInputs inputs) {
    inputs.clawIR = clawGate.get();
    inputs.clampPistonValue = clampPiston.get();
    inputs.launchPistonValue = launchPiston.get();

    inputs.rightVelocityRadPerSec = rightMotor.getVelocity().getValueAsDouble();
    inputs.rightAppliedVolts = rightMotor.getMotorVoltage().getValueAsDouble();
    inputs.rightCurrentAmps = leftMotor.getStatorCurrent().getValueAsDouble();

    inputs.leftVelocityRadPerSec = leftMotor.getVelocity().getValueAsDouble();
    inputs.leftAppliedVolts = leftMotor.getMotorVoltage().getValueAsDouble();
    inputs.leftCurrentAmps = rightMotor.getStatorCurrent().getValueAsDouble();
  }

    @Override
    public void setRightVoltage(double voltage){
        rightMotor.setControl(rightVoltage.withOutput(voltage));
    }

    @Override
    public void setLeftVoltage(double voltage){
        leftMotor.setControl(leftVoltage.withOutput(voltage));
    }

    @Override
  public void setClampPistonState(Value value) {
    clampPiston.set(value);
  }

  @Override
  public void setLaunchPistonState(Value value) {
    launchPiston.set(value);
  }

  @Override
  public boolean getBeamBreakState() {
    return clawGate.get();
  }

  
}

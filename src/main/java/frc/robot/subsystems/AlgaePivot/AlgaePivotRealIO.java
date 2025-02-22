package frc.robot.subsystems.AlgaePivot;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.util.Units;
import frc.robot.Constants;
import frc.robot.Constants.AlgaePivot;
import frc.robot.subsystems.AlgaePivot.AlgaePivotState.InputState;

public class AlgaePivotRealIO implements AlgaePivotIO {
  //TODO: make sure functions are implemented in subsystem properly
  TalonFX armMotor = new TalonFX(AlgaePivot.MOTOR_PORT, Constants.CANBus);
  CANcoder armEncoder = new CANcoder(AlgaePivot.ENCODER_PORT, Constants.CANBus);
  double voltage = 0;
  MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0);

  public AlgaePivotRealIO(){
    TalonFXConfiguration generalConfig = new TalonFXConfiguration();
    MotorOutputConfigs motorConfig = new MotorOutputConfigs();
    ClosedLoopRampsConfigs voltageRampConfig = new ClosedLoopRampsConfigs();
    CurrentLimitsConfigs currentLimitConfig = new CurrentLimitsConfigs();

    motorConfig.withPeakForwardDutyCycle(1);
    motorConfig.withPeakReverseDutyCycle(1);
        
    voltageRampConfig.withVoltageClosedLoopRampPeriod(0.5);

    currentLimitConfig.withStatorCurrentLimit(20);
    currentLimitConfig.withStatorCurrentLimitEnable(true);

    MotionMagicConfigs motionMagicConfigs = new MotionMagicConfigs();
    motionMagicConfigs.MotionMagicCruiseVelocity = Constants.AlgaePivot.CRUISE_VELOCITY;
    motionMagicConfigs.MotionMagicAcceleration = Constants.AlgaePivot.ACCELERATION;
    motionMagicConfigs.MotionMagicJerk = Constants.AlgaePivot.JERK;

    generalConfig.withMotionMagic(motionMagicConfigs);
    generalConfig.withMotorOutput(motorConfig);
    generalConfig.withClosedLoopRamps(voltageRampConfig);
    generalConfig.withCurrentLimits(currentLimitConfig);

    generalConfig.Slot0.kS = 0;
    generalConfig.Slot0.kA = 0;
    generalConfig.Slot0.kG = 0;
    generalConfig.Slot0.kV = 0;
    generalConfig.Slot0.kP = 0;
    generalConfig.Slot0.kI = 0;
    generalConfig.Slot0.kD = 0;

    armMotor.getConfigurator().apply(generalConfig);
    armMotor.setNeutralMode(NeutralModeValue.Brake);
    armMotor.setControl(new StaticBrake());

    CANcoderConfiguration armEncoderConfig = new CANcoderConfiguration();
    armEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    armEncoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    armEncoderConfig.MagnetSensor.MagnetOffset = Constants.AlgaePivot.OFFSET;
    armEncoder.getConfigurator().apply(armEncoderConfig);
  }

  double currentAngleDegrees = 0;
  double currentVelocityDegreesPerSecond = 0;

  @Override
  public void updateAlgaePivotInputs(AlgaePivotIOInputs inputs) {
    currentAngleDegrees = Units.radiansToDegrees(2 * Math.PI * (armEncoder.getAbsolutePosition().getValueAsDouble() - Constants.AlgaePivot.kEncoderOffset));
    currentVelocityDegreesPerSecond = Units.rotationsToDegrees(Units.radiansPerSecondToRotationsPerMinute(armMotor.getVelocity().getValueAsDouble() * 2 * Math.PI /  Constants.AlgaePivot.GEAR_RATIO));
    
    inputs.currentAngleDegrees = currentAngleDegrees;
    inputs.currentVelocityDegreesPerSecond = currentVelocityDegreesPerSecond;

    inputs.currentAngleRadians = 2 * Math.PI * (armEncoder.getAbsolutePosition().getValueAsDouble() - Constants.AlgaePivot.kEncoderOffset);
    inputs.currentVelocityRadiansPerSecond =  armMotor.getVelocity().getValueAsDouble() * 2 * Math.PI /  Constants.AlgaePivot.GEAR_RATIO;

    inputs.pivotVoltage = armMotor.getSupplyVoltage().getValueAsDouble();
    inputs.pivotCurrent = armMotor.getStatorCurrent().getValueAsDouble();
  }

  @Override
    public void setProfiled(double target, double additionalVoltage){
      target = Units.radiansToRotations(target);
      armMotor.setControl(motionMagicVoltage.withPosition(target).withFeedForward(additionalVoltage));
    }
    
    @Override
    public void setVoltage(double voltage){
        armMotor.setVoltage(voltage);
    }

    @Override
    public InputState getAlgaePivotState() {
      return new AlgaePivotState.InputState(
        currentAngleDegrees,
        currentVelocityDegreesPerSecond);
    }
 }

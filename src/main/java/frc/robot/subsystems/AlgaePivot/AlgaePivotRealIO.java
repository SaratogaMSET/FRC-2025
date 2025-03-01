package frc.robot.subsystems.AlgaePivot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants;
import frc.robot.Constants.AlgaePivot;

public class AlgaePivotRealIO implements AlgaePivotIO {
  private final TalonFX armMotor;
  private final CANcoder armEncoder;
  double voltage = 0;

  MotionMagicTorqueCurrentFOC pivotMotionMagicTorqueCurrentFOC =
      new MotionMagicTorqueCurrentFOC(0).withSlot(0);

  PositionVoltage pivotPositionVoltage = new PositionVoltage(0).withSlot(0);

  public AlgaePivotRealIO() {
    TalonFXConfiguration generalConfig = new TalonFXConfiguration();
    MotorOutputConfigs motorConfig = new MotorOutputConfigs();
    ClosedLoopRampsConfigs voltageRampConfig = new ClosedLoopRampsConfigs();
    CurrentLimitsConfigs currentLimitConfig = new CurrentLimitsConfigs();

    armMotor = new TalonFX(AlgaePivot.MOTOR_PORT, Constants.CANBus);
    armEncoder = new CANcoder(AlgaePivot.ENCODER_PORT, Constants.CANBus);

    motorConfig.withPeakForwardDutyCycle(1);
    motorConfig.withPeakReverseDutyCycle(1);

    voltageRampConfig.withVoltageClosedLoopRampPeriod(0.5);

    currentLimitConfig.withStatorCurrentLimit(20);
    currentLimitConfig.withStatorCurrentLimitEnable(true);

    MotionMagicConfigs motionMagicConfigs = generalConfig.MotionMagic;
    motionMagicConfigs.MotionMagicCruiseVelocity = Constants.AlgaePivot.CRUISE_VELOCITY;
    motionMagicConfigs.MotionMagicAcceleration = Constants.AlgaePivot.ACCELERATION;
    motionMagicConfigs.MotionMagicJerk = Constants.AlgaePivot.JERK;

    generalConfig.withMotionMagic(motionMagicConfigs);
    generalConfig.withMotorOutput(motorConfig);
    generalConfig.withClosedLoopRamps(voltageRampConfig);
    generalConfig.withCurrentLimits(currentLimitConfig);

    generalConfig.Slot0 =
        new Slot0Configs()
            .withKP(AlgaePivot.Real.kP)
            .withKD(AlgaePivot.Real.kD)
            .withKG(AlgaePivot.Real.kG)
            .withKA(AlgaePivot.Real.kA)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    generalConfig.Feedback.FeedbackRemoteSensorID = armEncoder.getDeviceID();
    generalConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    generalConfig.Feedback.SensorToMechanismRatio = AlgaePivot.K_SENSOR_TO_MECHANISM;
    generalConfig.Feedback.RotorToSensorRatio = AlgaePivot.K_ROTOR_TO_SENSOR;
    generalConfig
        .TorqueCurrent
        .withPeakForwardTorqueCurrent(Amps.of(120))
        .withPeakReverseTorqueCurrent(Amps.of(-120));

    armMotor.getConfigurator().apply(generalConfig);
    armMotor.setNeutralMode(NeutralModeValue.Brake);
    armMotor.setControl(new StaticBrake());

    CANcoderConfiguration armEncoderConfig = new CANcoderConfiguration();
    armEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    armEncoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    armEncoderConfig.MagnetSensor.MagnetOffset = Constants.AlgaePivot.OFFSET;
    armEncoder.getConfigurator().apply(armEncoderConfig);
  }

  double currentAngleRadians = 0;
  double currentVelocityRadiansPerSecond = 0;

  @Override
  public void updateAlgaePivotInputs(AlgaePivotIOInputs inputs) {
    currentAngleRadians =
        2
            * Math.PI
            * (armEncoder.getAbsolutePosition().getValueAsDouble()
                - Constants.AlgaePivot.kEncoderOffset);
    currentVelocityRadiansPerSecond =
        Units.radiansPerSecondToRotationsPerMinute(
            armMotor.getVelocity().getValueAsDouble()
                * 2
                * Math.PI
                / Constants.AlgaePivot.GEAR_RATIO);

    inputs.currentAngleDegrees =
        Units.radiansToDegrees(
            2
                * Math.PI
                * (armEncoder.getAbsolutePosition().getValueAsDouble()
                    - Constants.AlgaePivot.kEncoderOffset));
    ;
    inputs.currentVelocityDegreesPerSecond =
        Units.rotationsToDegrees(
            Units.radiansPerSecondToRotationsPerMinute(
                armMotor.getVelocity().getValueAsDouble()
                    * 2
                    * Math.PI
                    / Constants.AlgaePivot.GEAR_RATIO));
    ;

    inputs.currentAngleRadians = currentAngleRadians;
    inputs.currentVelocityRadiansPerSecond = currentVelocityRadiansPerSecond;

    inputs.pivotVoltage = armMotor.getSupplyVoltage().getValueAsDouble();
    inputs.pivotCurrent = armMotor.getStatorCurrent().getValueAsDouble();
  }

  @Override
  public void setProfiled(double target, double additionalVoltage) {
    target = Units.radiansToRotations(target);
    armMotor.setControl(
        pivotPositionVoltage.withPosition(target).withFeedForward(additionalVoltage));
  }

  @Override
  public void setProfiledMotionMagic(double target, double additionalVoltage) {
    target = Units.radiansToRotations(target);
    armMotor.setControl(
        pivotMotionMagicTorqueCurrentFOC.withPosition(target).withFeedForward(additionalVoltage));
  }

  @Override
  public void setProfiledMotionMagic(double target) {
    setProfiled(target, 0);
  }

  @Override
  public void setVoltage(double voltage) {
    armMotor.setVoltage(voltage);
  }
}

package frc.robot.subsystems.Arm;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants.CoralArmConstants;
import frc.robot.Constants.CoralStrafeConstants;
import frc.robot.RobotState;

public class ArmIOReal implements ArmIO {
  private final TalonFX armTalon;
  private final CANcoder armEncoder;

  private final TalonFX strafeTalon;
  private final CANcoder strafeEncoder;

  PositionVoltage armPositionVoltage = new PositionVoltage(0).withSlot(0);
  PositionVoltage strafePositionVoltage = new PositionVoltage(0).withSlot(0);

  MotionMagicTorqueCurrentFOC armMotionMagicTorqueCurrentFOC =
      new MotionMagicTorqueCurrentFOC(0).withSlot(0);
  MotionMagicTorqueCurrentFOC strafeMotionMagicVoltage =
      new MotionMagicTorqueCurrentFOC(0).withSlot(0);

  public ArmIOReal() {
    TalonFXConfiguration armConfig = new TalonFXConfiguration();
    armTalon = new TalonFX(CoralArmConstants.K_MOTOR_PORT);
    armEncoder = new CANcoder(CoralArmConstants.K_ENCODER_PORT);

    armConfig.Slot0 =
        new Slot0Configs()
            .withKP(CoralArmConstants.Real.kP)
            .withKD(CoralArmConstants.Real.kD)
            .withKG(CoralArmConstants.Real.kG)
            .withKA(CoralArmConstants.Real.kA)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    MotionMagicConfigs armMotionMagicConfigs = armConfig.MotionMagic;
    armMotionMagicConfigs.MotionMagicCruiseVelocity = 80; // Target cruise velocity of 80 rps
    armMotionMagicConfigs.MotionMagicAcceleration =
        160; // Target acceleration of 160 rps/s (0.5 seconds)
    armMotionMagicConfigs.MotionMagicJerk = 1600; // Target jerk of 1600 rps/s/s (0.1 seconds)

    CANcoderConfiguration armEncoderConfig = new CANcoderConfiguration();
    armEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    armEncoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    armEncoderConfig.MagnetSensor.MagnetOffset = 0.4; // TODO update this value
    armEncoder.getConfigurator().apply(armEncoderConfig);

    armConfig.Feedback.FeedbackRemoteSensorID = armEncoder.getDeviceID();
    armConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    armConfig.Feedback.SensorToMechanismRatio = CoralArmConstants.K_SENSOR_TO_MECHANISM;
    armConfig.Feedback.RotorToSensorRatio = CoralArmConstants.K_ROTOR_TO_SENSOR;
    armConfig
        .TorqueCurrent
        .withPeakForwardTorqueCurrent(Amps.of(120))
        .withPeakReverseTorqueCurrent(Amps.of(-120));

    armTalon.getConfigurator().apply(armConfig);

    strafeTalon = new TalonFX(CoralArmConstants.K_MOTOR_PORT);
    strafeEncoder = new CANcoder(CoralArmConstants.K_ENCODER_PORT);

    TalonFXConfiguration strafeConfig = new TalonFXConfiguration();

    strafeConfig.Slot0 =
        new Slot0Configs()
            .withKP(CoralStrafeConstants.Real.kP)
            .withKD(CoralStrafeConstants.Real.kD)
            .withKA(CoralStrafeConstants.Real.kA)
            .withKS(CoralStrafeConstants.Real.kS)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    MotionMagicConfigs strafeMotionMagicConfigs = strafeConfig.MotionMagic;
    strafeMotionMagicConfigs.MotionMagicCruiseVelocity = 80; // Target cruise velocity of 80 rps
    strafeMotionMagicConfigs.MotionMagicAcceleration =
        160; // Target acceleration of 160 rps/s (0.5 seconds)
    strafeMotionMagicConfigs.MotionMagicJerk = 1600; // Target jerk of 1600 rps/s/s (0.1 seconds)

    CANcoderConfiguration strafeENcoderConfiguration = new CANcoderConfiguration();
    strafeENcoderConfiguration.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    strafeENcoderConfiguration.MagnetSensor.SensorDirection =
        SensorDirectionValue.CounterClockwise_Positive;
    strafeENcoderConfiguration.MagnetSensor.MagnetOffset = 0.4; // TODO update this value
    strafeEncoder.getConfigurator().apply(armEncoderConfig);

    strafeConfig.Feedback.FeedbackRemoteSensorID = armEncoder.getDeviceID();
    strafeConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    strafeConfig.Feedback.SensorToMechanismRatio = CoralStrafeConstants.K_SENSOR_TO_MECHANISM;
    strafeConfig.Feedback.RotorToSensorRatio = CoralStrafeConstants.K_ROTOR_TO_SENSOR;
    strafeConfig
        .TorqueCurrent
        .withPeakForwardTorqueCurrent(Amps.of(120))
        .withPeakReverseTorqueCurrent(Amps.of(-120));
    strafeTalon.getConfigurator().apply(strafeConfig);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    inputs.armRad = Units.rotationsToRadians(armTalon.getPosition().getValueAsDouble());
    inputs.armRadPerSec = Units.rotationsToRadians(armTalon.getVelocity().getValueAsDouble());
    inputs.armVoltage = armTalon.getMotorVoltage().getValueAsDouble();
    inputs.armCurrent = armTalon.getStatorCurrent().getValueAsDouble();

    inputs.strafeMeters =
        RobotState.rotationsToMetersElevator(
            strafeTalon.getPosition().getValueAsDouble(), CoralStrafeConstants.DRUM_RADIUS_METERS);
    inputs.strafeMetersPerSec =
        RobotState.rotationsToMetersElevator(
            strafeTalon.getVelocity().getValueAsDouble(), CoralStrafeConstants.DRUM_RADIUS_METERS);

    inputs.strafeVoltage = strafeTalon.getMotorVoltage().getValueAsDouble();
    inputs.strafeCurrent = strafeTalon.getStatorCurrent().getValueAsDouble();
  }

  @Override
  public void setProfiledMotionMagic(double armTarget, double strafeTarget) {
    setProfiled(armTarget, 0, strafeTarget, 0);
  }

  public void setProfiledMotionMagic(
      double armTarget,
      double additionalVoltageArm,
      double strafeTarget,
      double additionalVoltageStrafe) {
    armTarget = Units.radiansToRotations(armTarget);
    // TODO: figure out how to convert strafeTarget to rotations from meters
    strafeTarget =
        RobotState.metersToRotationsElevator(strafeTarget, CoralStrafeConstants.DRUM_RADIUS_METERS);
    armTalon.setControl(
        armMotionMagicTorqueCurrentFOC
            .withPosition(armTarget)
            .withFeedForward(additionalVoltageArm));
    strafeTalon.setControl(
        strafeMotionMagicVoltage
            .withPosition(strafeTarget)
            .withFeedForward(additionalVoltageStrafe));
  }

  @Override
  public void setProfiled(
      double armTarget,
      double additionalVoltageArm,
      double strafeTarget,
      double additionalVoltageStrafe) {
    armTarget = Units.radiansToRotations(armTarget);
    strafeTarget =
        RobotState.metersToRotationsElevator(strafeTarget, CoralStrafeConstants.DRUM_RADIUS_METERS);
    armTalon.setControl(
        armPositionVoltage.withPosition(armTarget).withFeedForward(additionalVoltageArm));
    strafeTalon.setControl(
        strafePositionVoltage.withPosition(strafeTarget).withFeedForward(additionalVoltageStrafe));
  }

  @Override
  public void setVoltage(double armVoltage, double strafeVoltage) {
    armTalon.setVoltage(armVoltage);
    strafeTalon.setVoltage(strafeVoltage);
  }

  @Override
  public void setArmVoltage(double armVoltage) {
    armTalon.setVoltage(armVoltage);
  }

  @Override
  public void setStrafeVoltage(double strafeVoltage) {
    strafeTalon.setVoltage(strafeVoltage);
  }
}

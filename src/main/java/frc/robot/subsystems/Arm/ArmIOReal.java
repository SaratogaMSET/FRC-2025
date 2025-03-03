package frc.robot.subsystems.Arm;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

public class ArmIOReal implements ArmIO {
  private final TalonFX armTalon;
  private final CANcoder armEncoder;

  private final StatusSignal<Angle> armRotations;
  private final StatusSignal<AngularVelocity> armRotationsPerSec;
  private final StatusSignal<Voltage> armVoltage;
  private final StatusSignal<Current> armCurrent;
  private final StatusSignal<Temperature> armTemp;

  private final TalonFX strafeTalon;
  private final CANcoder strafeEncoder;

  private final StatusSignal<Angle> strafeRotations;
  private final StatusSignal<AngularVelocity> strafeRotationsPerSec;
  private final StatusSignal<Voltage> strafeVoltage;
  private final StatusSignal<Current> strafeCurrent;
  private final StatusSignal<Temperature> strafeTemp;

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

    // TODO update with real values
    CANcoderConfiguration armEncoderConfig = new CANcoderConfiguration();
    armEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    armEncoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    armEncoderConfig.MagnetSensor.MagnetOffset = 0.4; // TODO update this value
    armEncoder.getConfigurator().apply(armEncoderConfig);

    armConfig.Feedback.FeedbackRemoteSensorID = armEncoder.getDeviceID();
    armConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    armConfig.Feedback.SensorToMechanismRatio = CoralArmConstants.K_SENSOR_TO_MECHANISM;
    armConfig.Feedback.RotorToSensorRatio = CoralArmConstants.K_ROTOR_TO_SENSOR;
    armConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    armConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    armConfig.TorqueCurrent.PeakForwardTorqueCurrent = 160.0;
    armConfig.TorqueCurrent.PeakReverseTorqueCurrent = -160.0;
    armConfig.CurrentLimits.StatorCurrentLimit = 160.0;
    armConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    armConfig.CurrentLimits.SupplyCurrentLimit = 30;
    armConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    armTalon.getConfigurator().apply(armConfig);

    armRotations = armTalon.getPosition();
    armRotationsPerSec = armTalon.getVelocity();
    armVoltage = armTalon.getMotorVoltage();
    armCurrent = armTalon.getStatorCurrent();
    armTemp = armTalon.getDeviceTemp();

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

    CANcoderConfiguration strafeEncoderConfiguration = new CANcoderConfiguration();
    strafeEncoderConfiguration.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    strafeEncoderConfiguration.MagnetSensor.SensorDirection =
        SensorDirectionValue.CounterClockwise_Positive;
    strafeEncoderConfiguration.MagnetSensor.MagnetOffset = 0.4; // TODO update this value
    strafeEncoder.getConfigurator().apply(strafeEncoderConfiguration);

    strafeConfig.Feedback.FeedbackRemoteSensorID = armEncoder.getDeviceID();
    strafeConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    strafeConfig.Feedback.SensorToMechanismRatio = CoralStrafeConstants.K_SENSOR_TO_MECHANISM;
    strafeConfig.Feedback.RotorToSensorRatio = CoralStrafeConstants.K_ROTOR_TO_SENSOR;
    strafeConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    strafeConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    strafeConfig.TorqueCurrent.PeakForwardTorqueCurrent = 160.0;
    strafeConfig.TorqueCurrent.PeakReverseTorqueCurrent = -160.0;
    strafeConfig.CurrentLimits.StatorCurrentLimit = 160.0;
    strafeConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    strafeConfig.CurrentLimits.SupplyCurrentLimit = 30;
    strafeConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    strafeTalon.getConfigurator().apply(strafeConfig);

    strafeRotations = strafeTalon.getPosition();
    strafeRotationsPerSec = strafeTalon.getVelocity();
    strafeVoltage = strafeTalon.getMotorVoltage();
    strafeCurrent = strafeTalon.getStatorCurrent();
    strafeTemp = strafeTalon.getDeviceTemp();

    // BaseStatusSignal.setUpdateFrequencyForAll(
    //     50.0,
    //     armRotations,
    //     armRotationsPerSec,
    //     armVoltage,
    //     armCurrent,
    //     armTemp,
    //     strafeRotations,
    //     strafeRotationsPerSec,
    //     strafeVoltage,
    //     strafeCurrent,
    //     strafeTemp);
    // ParentDevice.optimizeBusUtilizationForAll(armTalon, strafeTalon);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        armRotations,
        armRotationsPerSec,
        armVoltage,
        armCurrent,
        armTemp,
        strafeRotations,
        strafeRotationsPerSec,
        strafeVoltage,
        strafeCurrent,
        strafeTemp);
    inputs.armRad = Units.rotationsToRadians(armRotations.getValueAsDouble());
    inputs.armRadPerSec = Units.rotationsToRadians(armRotationsPerSec.getValueAsDouble());
    inputs.armVoltage = armVoltage.getValueAsDouble();
    inputs.armCurrent = armCurrent.getValueAsDouble();
    inputs.armTemp = armTemp.getValueAsDouble();

    inputs.strafeMeters =
        RobotState.rotationsToMetersElevator(
            strafeRotations.getValueAsDouble(), CoralStrafeConstants.DRUM_RADIUS_METERS);
    inputs.strafeMetersPerSec =
        RobotState.rotationsToMetersElevator(
            strafeRotationsPerSec.getValueAsDouble(), CoralStrafeConstants.DRUM_RADIUS_METERS);

    inputs.strafeVoltage = strafeVoltage.getValueAsDouble();
    inputs.strafeCurrent = strafeCurrent.getValueAsDouble();
    inputs.strafeTemp = strafeTemp.getValueAsDouble();
  }

  @Override
  public void setProfiledMotionMagicTorque(double armTarget, double strafeTarget) {
    setProfiledMotionMagicTorque(armTarget, 0, strafeTarget, 0);
  }

  public void setProfiledMotionMagicTorque(
      double armTarget,
      double additionalCurrentArm,
      double strafeTarget,
      double additionalCurrentStrafe) {
    armTarget = Units.radiansToRotations(armTarget);
    // TODO: figure out how to convert strafeTarget to rotations from meters
    strafeTarget =
        RobotState.metersToRotationsElevator(strafeTarget, CoralStrafeConstants.DRUM_RADIUS_METERS);
    Logger.recordOutput("Coral/Arm Target", armTarget);
    Logger.recordOutput("Coral/Strafe Target", strafeTarget);
    armTalon.setControl(
        armMotionMagicTorqueCurrentFOC
            .withPosition(armTarget)
            .withFeedForward(additionalCurrentArm));
    strafeTalon.setControl(
        strafeMotionMagicVoltage
            .withPosition(strafeTarget)
            .withFeedForward(additionalCurrentStrafe));
  }

  @Override
  public void setPositionVoltage(
      double armTarget,
      double additionalVoltageArm,
      double strafeTarget,
      double additionalVoltageStrafe) {
    armTarget = Units.radiansToRotations(armTarget);
    strafeTarget =
        RobotState.metersToRotationsElevator(strafeTarget, CoralStrafeConstants.DRUM_RADIUS_METERS);
    Logger.recordOutput("Coral/Arm Target", armTarget);
    Logger.recordOutput("Coral/Strafe Target", strafeTarget);
    armTalon.setControl(
        armPositionVoltage.withPosition(armTarget).withFeedForward(additionalVoltageArm));
    strafeTalon.setControl(
        strafePositionVoltage.withPosition(strafeTarget).withFeedForward(additionalVoltageStrafe));
  }

  public void setPositionVoltage(double armTarget, double strafeTarget) {
    setPositionVoltage(armTarget, 0, strafeTarget, 0);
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
  public void resetStrafeEncoder() {
    strafeTalon.setPosition(
        RobotState.metersToRotationsElevator(
            CoralStrafeConstants.MAX_HEIGHT, CoralStrafeConstants.DRUM_RADIUS_METERS));
  }

  @Override
  public void setStrafeVoltage(double strafeVoltage) {
    strafeTalon.setVoltage(strafeVoltage);
  }
}

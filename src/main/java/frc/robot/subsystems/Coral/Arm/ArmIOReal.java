package frc.robot.subsystems.Coral.Arm;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.util.PhoenixUtil;
import org.littletonrobotics.junction.Logger;

public class ArmIOReal implements ArmIO {
  private final TalonFX armTalon;
  private final CANcoder armEncoder;

  private final StatusSignal<Angle> armRotations;
  private final StatusSignal<AngularVelocity> armRotationsPerSec;
  private final StatusSignal<Voltage> armVoltage;
  private final StatusSignal<Current> armTorqueCurrent;
  private final StatusSignal<Current> armSupplyCurrent;
  private final StatusSignal<Temperature> armTemp;
  private final StatusSignal<Double> closedLoopReference;
  private final Debouncer motorConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer encoderConnectedDebouncer = new Debouncer(0.5);

  PositionVoltage armPositionVoltage = new PositionVoltage(0).withSlot(0).withUpdateFreqHz(0);

  MotionMagicVoltage armMotionMagicVoltage =
      new MotionMagicVoltage(0).withSlot(0).withUpdateFreqHz(0).withEnableFOC(true);

  DynamicMotionMagicVoltage armDynamicMotionMagicVoltage =
      new DynamicMotionMagicVoltage(0, 1.25, 1.5, 6)
          .withSlot(0)
          .withUpdateFreqHz(0)
          .withEnableFOC(true);

  public ArmIOReal() {
    TalonFXConfiguration armConfig = new TalonFXConfiguration();
    armTalon = new TalonFX(CoralArmConstants.K_MOTOR_PORT, Constants.CAN_BUS);
    armEncoder = new CANcoder(CoralArmConstants.K_ENCODER_PORT, Constants.CAN_BUS);

    armConfig.Slot0 =
        new Slot0Configs()
            .withKP(40)
            .withKD(0)
            .withKS(0.25)
            .withKV(4.4)
            .withKG(0)
            .withKA(0.25)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign)
            .withGravityType(GravityTypeValue.Arm_Cosine);

    MotionMagicConfigs armMotionMagicConfigs = armConfig.MotionMagic;
    armMotionMagicConfigs.MotionMagicCruiseVelocity =
        2.14; // 2.14; // Target cruise velocity of 2.14 rps
    armMotionMagicConfigs.MotionMagicAcceleration =
        4.15; // 8.56; // Target acceleration of 8.56 rps/s
    armMotionMagicConfigs.MotionMagicJerk = 12; // 34; // Target jerk of 34 rps/s/s

    CANcoderConfiguration armEncoderConfig = new CANcoderConfiguration();
    armEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    armEncoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    armEncoderConfig.MagnetSensor.MagnetOffset = -0.290771;
    PhoenixUtil.tryUntilOk(5, () -> armEncoder.getConfigurator().apply(armEncoderConfig));

    armConfig.Feedback.FeedbackRemoteSensorID = armEncoder.getDeviceID();
    armConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    armConfig.Feedback.SensorToMechanismRatio = CoralArmConstants.K_SENSOR_TO_MECHANISM;
    armConfig.Feedback.RotorToSensorRatio = CoralArmConstants.K_ROTOR_TO_SENSOR;
    armConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    armConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    armConfig.TorqueCurrent.PeakForwardTorqueCurrent = 160.0;
    armConfig.TorqueCurrent.PeakReverseTorqueCurrent = -160.0;
    armConfig.CurrentLimits.StatorCurrentLimit = 100.0;
    armConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    armConfig.CurrentLimits.SupplyCurrentLimit = 40;
    armConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    PhoenixUtil.tryUntilOk(5, () -> armTalon.getConfigurator().apply(armConfig));

    armRotations = armTalon.getPosition();
    armRotationsPerSec = armTalon.getVelocity();
    armVoltage = armTalon.getMotorVoltage();
    armTorqueCurrent = armTalon.getTorqueCurrent();
    armSupplyCurrent = armTalon.getSupplyCurrent();
    armTemp = armTalon.getDeviceTemp();
    closedLoopReference = armTalon.getClosedLoopReference();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, armRotations, armRotationsPerSec, armVoltage, armTorqueCurrent, armTemp);

    ParentDevice.optimizeBusUtilizationForAll(armTalon);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    double entryTime = Timer.getFPGATimestamp();
    var motorStatus =
        BaseStatusSignal.refreshAll(
            armVoltage, armSupplyCurrent, armTorqueCurrent, armTemp, closedLoopReference);

    var encoderStatus = BaseStatusSignal.refreshAll(armRotations, armRotationsPerSec);

    BaseStatusSignal.refreshAll(armRotations, armRotationsPerSec);

    inputs.armRad = Units.rotationsToRadians(armRotations.getValueAsDouble());
    inputs.armRadPerSec = Units.rotationsToRadians(armRotationsPerSec.getValueAsDouble());
    inputs.armVoltage = armVoltage.getValueAsDouble();
    inputs.armTorqueCurrent = armTorqueCurrent.getValueAsDouble();
    inputs.armSupplyCurrent = armSupplyCurrent.getValueAsDouble();
    inputs.armTemp = armTemp.getValueAsDouble();
    inputs.closedLoopReference = closedLoopReference.getValueAsDouble();
    inputs.motorConnected = motorConnectedDebouncer.calculate(motorStatus.isOK());
    inputs.encoderConnected = encoderConnectedDebouncer.calculate(encoderStatus.isOK());

    double exitTime = Timer.getFPGATimestamp();
    Logger.recordOutput("Input Time/Arm", exitTime - entryTime);
  }

  @Override
  public void setMotionMagicVoltage(double armTarget, double additionalVoltage) {
    armTarget = Units.radiansToRotations(armTarget);
    Logger.recordOutput("Arm/Arm Target Rotations", armTarget);
    armTalon.setControl(
        armMotionMagicVoltage.withPosition(armTarget).withFeedForward(additionalVoltage));
  }

  @Override
  public void setMotionMagicVoltage(double armTarget) {
    setMotionMagicVoltage(armTarget, 0);
  }

  @Override
  public void setMotionMagicVoltageSlow(double armTarget, double additionalVoltage) {
    armTarget = Units.radiansToRotations(armTarget);
    Logger.recordOutput("Arm/Arm Target Rotations", armTarget);
    armTalon.setControl(
        armDynamicMotionMagicVoltage.withPosition(armTarget).withFeedForward(additionalVoltage));
  }

  @Override
  public void setMotionMagicVoltageSlow(double armTarget) {
    setMotionMagicVoltageSlow(armTarget, 0);
  }

  @Override
  public void setVoltage(double voltage) {
    armTalon.setVoltage(voltage);
  }

  @Override
  public void stop() {
    armTalon.setVoltage(0);
    armTalon.stopMotor();
  }

  @Override
  public void setBrakeMode(boolean enabled) {
    new Thread(
            () ->
                armTalon.setNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast))
        .start();
  }
}

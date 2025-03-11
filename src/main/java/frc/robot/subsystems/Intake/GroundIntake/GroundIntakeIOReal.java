package frc.robot.subsystems.Intake.GroundIntake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants.GroundIntakeConstants;
import org.littletonrobotics.junction.Logger;

public class GroundIntakeIOReal implements GroundIntakeIO {
  private final TalonFX talon;
  private final DutyCycleEncoder encoder;

  double previousRad;
  double previousRadTimestamp;

  private final StatusSignal<Angle> rotations;
  private final StatusSignal<AngularVelocity> rotationsPerSec;
  private final StatusSignal<Voltage> voltage;
  private final StatusSignal<Current> current;
  private final StatusSignal<Temperature> temp;
  private final Debouncer motorConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer encoderConnectedDebouncer = new Debouncer(0.5);

  PositionVoltage positionVoltage = new PositionVoltage(0).withSlot(0);
  MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0).withSlot(0);

  public GroundIntakeIOReal() {
    TalonFXConfiguration talonConfig = new TalonFXConfiguration();
    talon = new TalonFX(GroundIntakeConstants.K_MOTOR_PORT);
    encoder = new DutyCycleEncoder(GroundIntakeConstants.K_ENCODER_DIO, 1, 0.207);

    talonConfig.Slot0 =
        new Slot0Configs()
            .withKP(GroundIntakeConstants.Real.kP)
            .withKD(GroundIntakeConstants.Real.kD)
            .withKG(GroundIntakeConstants.Real.kG)
            .withKA(GroundIntakeConstants.Real.kA)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    MotionMagicConfigs armMotionMagicConfigs = talonConfig.MotionMagic;
    armMotionMagicConfigs.MotionMagicCruiseVelocity = 80; // Target cruise velocity of 80 rps
    armMotionMagicConfigs.MotionMagicAcceleration =
        160; // Target acceleration of 160 rps/s (0.5 seconds)
    armMotionMagicConfigs.MotionMagicJerk = 1600; // Target jerk of 1600 rps/s/s (0.1 seconds)

    // CANcoderConfiguration armEncoderConfig = new CANcoderConfiguration();
    // armEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    // armEncoderConfig.MagnetSensor.SensorDirection =
    // SensorDirectionValue.CounterClockwise_Positive;
    // armEncoderConfig.MagnetSensor.MagnetOffset = 0.4; // TODO update this value
    // encoder.getConfigurator().apply(armEncoderConfig);

    // talonConfig.Feedback.FeedbackRemoteSensorID = encoder.getDeviceID();
    // talonConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;

    talonConfig.Feedback.SensorToMechanismRatio = GroundIntakeConstants.K_SENSOR_TO_MECHANISM;
    talonConfig.Feedback.RotorToSensorRatio = GroundIntakeConstants.K_ROTOR_TO_SENSOR;

    talonConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    talonConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    talonConfig.TorqueCurrent.PeakForwardTorqueCurrent = 160.0;
    talonConfig.TorqueCurrent.PeakReverseTorqueCurrent = -160.0;
    talonConfig.CurrentLimits.StatorCurrentLimit = 160.0;
    talonConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    talonConfig.CurrentLimits.SupplyCurrentLimit = 30;
    talonConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    talon.getConfigurator().apply(talonConfig);

    rotations = talon.getPosition();
    rotationsPerSec = talon.getVelocity();
    voltage = talon.getMotorVoltage();
    current = talon.getStatorCurrent();
    temp = talon.getDeviceTemp();
    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, rotations, rotationsPerSec, voltage, current, temp);
    ParentDevice.optimizeBusUtilizationForAll(talon);
  }

  @Override
  public void updateInputs(GroundIntakeIOInputs inputs) {
    double entryTime = Timer.getFPGATimestamp();
    var motorStatus = BaseStatusSignal.refreshAll(rotations, rotationsPerSec);

    inputs.groundIntakeRad = Units.rotationsToRadians(encoder.get());
    inputs.groundIntakeRadPerSec =
        (inputs.groundIntakeRad - previousRad) / (Timer.getFPGATimestamp() - previousRadTimestamp);
    inputs.groundIntakeVoltage = voltage.getValueAsDouble();
    inputs.groundIntakeCurrent = current.getValueAsDouble();
    inputs.groundIntakeTemp = temp.getValueAsDouble();
    inputs.motorConnected = motorConnectedDebouncer.calculate(motorStatus.isOK());
    inputs.encoderConnected = encoderConnectedDebouncer.calculate(encoder.isConnected());
    double exitTime = Timer.getFPGATimestamp();
    previousRad = inputs.groundIntakeRad;
    previousRadTimestamp = exitTime;

    Logger.recordOutput("Input Time/Ground Intake", exitTime - entryTime);
  }

  @Override
  public void setVoltage(double voltage) {
    talon.setVoltage(voltage);
  }

  @Override
  public void setPositionVoltage(double target, double additionalVoltage) {
    target = Units.rotationsToRadians(target);
    talon.setControl(positionVoltage.withPosition(target).withFeedForward(additionalVoltage));
  }

  @Override
  public void setPositionVoltage(double target) {
    setPositionVoltage(target, 0);
  }

  @Override
  public void setProfiledMotionMagic(double target, double additionalVoltage) {
    target = Units.radiansToRotations(target);
    Logger.recordOutput("Ground Intake/Target", target);
    talon.setControl(motionMagicVoltage.withPosition(target).withFeedForward(additionalVoltage));
  }

  @Override
  public void setProfiledMotionMagic(double target) {
    setProfiledMotionMagic(target, 0);
  }

  @Override
  public void setBrakeMode(boolean enabled) {
    new Thread(
            () -> talon.setNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast))
        .start();
  }

  @Override
  public void stop() {
    talon.stopMotor();
  }
}

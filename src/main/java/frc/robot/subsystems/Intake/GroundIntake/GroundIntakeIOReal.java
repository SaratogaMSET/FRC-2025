package frc.robot.subsystems.Intake.GroundIntake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants.GroundIntakeConstants;
import frc.robot.util.RevThroughBoreEncoder;
import org.littletonrobotics.junction.Logger;

public class GroundIntakeIOReal implements GroundIntakeIO {
  private final TalonFX talon;
  private final RevThroughBoreEncoder encoder;

  double previousRad;
  double previousRadTimestamp;

  private final StatusSignal<Angle> rotations;
  private final StatusSignal<AngularVelocity> rotationsPerSec;
  private final StatusSignal<Voltage> voltage;
  private final StatusSignal<Current> torqueCurrent;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Temperature> temp;
  private boolean encoderConnected = false;
  private final Debouncer motorConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer encoderConnectedDebouncer = new Debouncer(0.5);

  VoltageOut voltageOut = new VoltageOut(0);
  PositionVoltage positionVoltage = new PositionVoltage(0).withSlot(0);
  MotionMagicVoltage motionMagicVoltage = new MotionMagicVoltage(0).withSlot(0);

  public GroundIntakeIOReal() {
    TalonFXConfiguration talonConfig = new TalonFXConfiguration();
    talon = new TalonFX(GroundIntakeConstants.K_MOTOR_PORT, "rio");
    encoder = new RevThroughBoreEncoder(GroundIntakeConstants.K_ENCODER_DIO);
    encoder.setOffset(Rotation2d.fromRadians(2));

    talonConfig.Slot0 =
        new Slot0Configs()
            .withKP(GroundIntakeConstants.Real.kP)
            .withKD(GroundIntakeConstants.Real.kD)
            .withKG(GroundIntakeConstants.Real.kG)
            .withKA(GroundIntakeConstants.Real.kA)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    talonConfig.Feedback.SensorToMechanismRatio = GroundIntakeConstants.K_SENSOR_TO_MECHANISM;
    talonConfig.Feedback.RotorToSensorRatio = GroundIntakeConstants.K_ROTOR_TO_SENSOR;

    talonConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    talonConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    talonConfig.CurrentLimits.StatorCurrentLimit = 90.0;
    talonConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    talonConfig.CurrentLimits.SupplyCurrentLimit = 30;
    talonConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    talon.getConfigurator().apply(talonConfig);

    rotations = talon.getPosition();
    rotationsPerSec = talon.getVelocity();
    voltage = talon.getMotorVoltage();
    torqueCurrent = talon.getTorqueCurrent();
    supplyCurrent = talon.getSupplyCurrent();
    temp = talon.getDeviceTemp();
    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, rotations, rotationsPerSec, voltage, torqueCurrent, supplyCurrent, temp);
    ParentDevice.optimizeBusUtilizationForAll(talon);
  }

  @Override
  public void updateInputs(GroundIntakeIOInputs inputs) {
    double entryTime = Timer.getFPGATimestamp();
    var motorStatus =
        BaseStatusSignal.refreshAll(
            rotations, rotationsPerSec, voltage, torqueCurrent, supplyCurrent, temp);

    // inputs.groundIntakeRad = Units.rotationsToRadians(encoder.get());
    inputs.groundIntakeRad = encoder.getAngle().getRadians();
    inputs.groundIntakeRadPerSec =
        (inputs.groundIntakeRad - previousRad) / (Timer.getFPGATimestamp() - previousRadTimestamp);
    inputs.groundIntakeVoltage = voltage.getValueAsDouble();
    inputs.groundIntakeTorqueCurrent = torqueCurrent.getValueAsDouble();
    inputs.groundIntakeSupplyCurrent = supplyCurrent.getValueAsDouble();
    inputs.groundIntakeTemp = temp.getValueAsDouble();

    inputs.motorConnected = motorConnectedDebouncer.calculate(motorStatus.isOK());
    encoderConnected = encoderConnectedDebouncer.calculate(encoder.isConnected());
    inputs.encoderConnected = encoderConnected;

    // inputs.encoderConnected = encoderConnectedDebouncer.calculate(encoder.isConnected());
    double exitTime = Timer.getFPGATimestamp();

    previousRad = inputs.groundIntakeRad;
    previousRadTimestamp = exitTime;

    Logger.recordOutput("Input Time/Ground Intake", exitTime - entryTime);
  }

  @Override
  public void setVoltage(double voltage) {
    if (encoderConnected) talon.setControl(voltageOut.withOutput(voltage));
    else talon.setControl(voltageOut.withOutput(0));
  }

  // @Override
  // public void setPositionVoltage(double target, double additionalVoltage) {
  //   target = Units.rotationsToRadians(target);
  //   talon.setControl(positionVoltage.withPosition(target).withFeedForward(additionalVoltage));
  // }

  // @Override
  // public void setPositionVoltage(double target) {
  //   setPositionVoltage(target, 0);
  // }

  // @Override
  // public void setProfiledMotionMagic(double target, double additionalVoltage) {
  //   target = Units.radiansToRotations(target);
  //   Logger.recordOutput("Ground Intake/Target", target);
  //   talon.setControl(motionMagicVoltage.withPosition(target).withFeedForward(additionalVoltage));
  // }

  // @Override
  // public void setProfiledMotionMagic(double target) {
  //   setProfiledMotionMagic(target, 0);
  // }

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

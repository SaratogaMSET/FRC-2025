package frc.robot.subsystems.Hang;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import frc.robot.Constants;
import frc.robot.Constants.Hang;
import org.littletonrobotics.junction.Logger;

public class HangIOReal implements HangIO {
  private final TalonFX hangMotor = new TalonFX(Hang.MOTOR, Constants.CANBus);
  private final CANcoder hangEncoder = new CANcoder(Hang.ENCODER, Constants.CANBus);
  private final DoubleSolenoid gearboxSolenoid =
      new DoubleSolenoid(
          PneumaticsModuleType.REVPH,
          Constants.Hang.FWD_SOLENOID_PORT,
          Constants.Hang.REV_SOLENOID_PORT);
  public Compressor compressor = new Compressor(PneumaticsModuleType.REVPH);

  final MotionMagicVoltage MotionMagicVoltage = new MotionMagicVoltage(0);

  TalonFXConfiguration hangTalonConfigs;
  CANcoderConfiguration canCoderConfigs;

  public HangIOReal() {
    configureTalonFX();
    configureCANcoder();
  }

  private void configureTalonFX() {
    hangTalonConfigs = new TalonFXConfiguration();

    // creating pid configs for turret motor
    var slot0Configs = hangTalonConfigs.Slot0; // TODO: find these values (kS, kV, kP)
    slot0Configs.kS = 0.0; // Feedforward gain for static friction
    slot0Configs.kA = 0.0; // Feedforward gain for acceleration
    slot0Configs.kV =
        0; // Feedforward gain for velocity  // A velocity target of 1 rps results in x V output
    slot0Configs.kP = 0; // An error of 1 rotation results in x V output
    slot0Configs.kI = 0; // no output for integrated error
    slot0Configs.kD = 0.0; // A velocity of 1 rps results in x V output
    slot0Configs.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

    // enable stator (output) and supply (input) current limits
    var limitConfigs = hangTalonConfigs.CurrentLimits;
    limitConfigs.StatorCurrentLimit = 20;
    limitConfigs.SupplyCurrentLimit = 20;
    limitConfigs.StatorCurrentLimitEnable = true;
    limitConfigs.SupplyCurrentLimitEnable = true;

    hangTalonConfigs.Feedback.FeedbackRemoteSensorID = hangEncoder.getDeviceID();
    hangTalonConfigs.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    hangTalonConfigs.Feedback.SensorToMechanismRatio =
        1.0; // TODO: the gear ratio between encoder and mechanism
    hangTalonConfigs.Feedback.RotorToSensorRatio =
        Constants.Hang
            .GEAR_RATIO; // sets the ratio of the rotor and encoder (shaft of motor and encoder)

    // Motion Magic Configuration
    MotionMagicConfigs motionMagicConfigs = hangTalonConfigs.MotionMagic;
    motionMagicConfigs.MotionMagicCruiseVelocity = 2000; // TODO: tune later
    motionMagicConfigs.MotionMagicAcceleration = 5000;
    motionMagicConfigs.MotionMagicJerk = 0;

    // Motor Output Configs
    MotorOutputConfigs hangTalonOutputConfigs = new MotorOutputConfigs();
    hangTalonOutputConfigs.PeakForwardDutyCycle = 1;
    hangTalonOutputConfigs.PeakReverseDutyCycle = 1;
    hangTalonOutputConfigs.DutyCycleNeutralDeadband = 0.0;
    hangTalonOutputConfigs.NeutralMode = NeutralModeValue.Brake;
    hangTalonOutputConfigs.Inverted =
        InvertedValue
            .Clockwise_Positive; // TODO Arvin: remember to see the motor on the bot and to invert
    // if needed

    // Closed-Loop Ramps
    ClosedLoopRampsConfigs voltageRampConfig = new ClosedLoopRampsConfigs();
    voltageRampConfig.VoltageClosedLoopRampPeriod = 0;

    hangTalonConfigs.withMotorOutput(hangTalonOutputConfigs);
    hangTalonConfigs.withClosedLoopRamps(voltageRampConfig);
    hangTalonConfigs.withCurrentLimits(hangTalonConfigs.CurrentLimits);

    hangMotor.getConfigurator().apply(hangTalonConfigs);
    hangMotor.setNeutralMode(hangTalonOutputConfigs.NeutralMode);
    hangMotor.setControl(new StaticBrake());
  }

  private void configureCANcoder() {
    // initialization of the encoder configuration
    canCoderConfigs = new CANcoderConfiguration();
    hangEncoder.getConfigurator().apply(canCoderConfigs);

    CANcoderConfiguration cc_cfg = new CANcoderConfiguration();

    hangEncoder.getConfigurator().apply(cc_cfg);
  }

  @Override
  public void updateInputs(HangIOInputs inputs) {
    // set inputs of the turret motors
    inputs.hangRad =
        Units.rotationsToRadians(hangMotor.getPosition().getValueAsDouble()); // radians position
    inputs.hangRadPerSec =
        Units.rotationsToRadians(
            hangMotor
                .getVelocity()
                .getValueAsDouble()); // radians per sec velocity (rate of change)
    inputs.hangVoltage = hangMotor.getMotorVoltage().getValueAsDouble(); // voltage volts
    inputs.hangCurrent = hangMotor.getStatorCurrent().getValueAsDouble(); // current amps
  }

  @Override
  public void setProfiled(double target, double additionalVoltage) {
    Logger.recordOutput("RealOutputs/Hang/TargetRadiansMotionMagic", target);
    // Convert the target position from radians to rotations
    double targetDegrees = Units.radiansToDegrees(target);

    Logger.recordOutput("RealOutputs/Hang/TargetDegreesMotionMagic", targetDegrees);

    double targetRotations = Units.radiansToRotations(target);
    // Set the motor to move to the target position with additional voltage
    Logger.recordOutput("RealOutputs/Hang/TargetRotationsMotionMagic", targetRotations);
    hangMotor.setControl(
        MotionMagicVoltage.withPosition(targetRotations)
            .withFeedForward(additionalVoltage)); // additional voltage is for feedforward
  }

  @Override
  public void setVoltage(double voltage) {
    hangMotor.setVoltage(voltage);
  }
}

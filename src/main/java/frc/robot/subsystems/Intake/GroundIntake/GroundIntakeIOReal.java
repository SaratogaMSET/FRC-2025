package frc.robot.subsystems.Intake.GroundIntake;

import static edu.wpi.first.units.Units.Amps;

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
import frc.robot.Constants.GroundIntakeConstants;

public class GroundIntakeIOReal implements GroundIntakeIO {
  private final TalonFX talon;
  private final CANcoder encoder;

  PositionVoltage positionVoltage = new PositionVoltage(0).withSlot(0);
  MotionMagicTorqueCurrentFOC motionMagicTorqueCurrentFOC =
      new MotionMagicTorqueCurrentFOC(0).withSlot(0);

  public GroundIntakeIOReal() {
    TalonFXConfiguration talonConfig = new TalonFXConfiguration();
    talon = new TalonFX(GroundIntakeConstants.K_MOTOR_PORT);
    encoder = new CANcoder(GroundIntakeConstants.K_ENCODER_PORT);

    talonConfig.Slot0 =
        new Slot0Configs()
            .withKP(CoralArmConstants.Real.kP)
            .withKD(CoralArmConstants.Real.kD)
            .withKG(CoralArmConstants.Real.kG)
            .withKA(CoralArmConstants.Real.kA)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    MotionMagicConfigs armMotionMagicConfigs = talonConfig.MotionMagic;
    armMotionMagicConfigs.MotionMagicCruiseVelocity = 80; // Target cruise velocity of 80 rps
    armMotionMagicConfigs.MotionMagicAcceleration =
        160; // Target acceleration of 160 rps/s (0.5 seconds)
    armMotionMagicConfigs.MotionMagicJerk = 1600; // Target jerk of 1600 rps/s/s (0.1 seconds)

    CANcoderConfiguration armEncoderConfig = new CANcoderConfiguration();
    armEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    armEncoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    armEncoderConfig.MagnetSensor.MagnetOffset = 0.4; // TODO update this value
    encoder.getConfigurator().apply(armEncoderConfig);

    talonConfig.Feedback.FeedbackRemoteSensorID = encoder.getDeviceID();
    talonConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    talonConfig.Feedback.SensorToMechanismRatio = CoralArmConstants.K_SENSOR_TO_MECHANISM;
    talonConfig.Feedback.RotorToSensorRatio = CoralArmConstants.K_ROTOR_TO_SENSOR;
    talonConfig
        .TorqueCurrent
        .withPeakForwardTorqueCurrent(Amps.of(120))
        .withPeakReverseTorqueCurrent(Amps.of(-120));

    talon.getConfigurator().apply(talonConfig);
  }

  @Override
  public void updateInputs(GroundIntakeIOInputs inputs) {
    inputs.groundIntakeVoltage = talon.getMotorVoltage().getValueAsDouble();
    inputs.groundIntakeCurrent = talon.getStatorCurrent().getValueAsDouble();
    inputs.groundIntakeRad = encoder.getPosition().getValueAsDouble();
    inputs.groundIntakeRadPerSec = encoder.getVelocity().getValueAsDouble();
  }

  @Override
  public void setVoltage(double voltage) {
    talon.setVoltage(voltage);
  }

  @Override
  public void setProfiled(double target, double additionalVoltage) {
    target = Units.rotationsToRadians(target);
    talon.setControl(positionVoltage.withPosition(target).withFeedForward(additionalVoltage));
  }

  public void setProfiledMotionMagic(double target, double additionalVoltage) {
    target = Units.rotationsToRadians(target);
    talon.setControl(
        motionMagicTorqueCurrentFOC.withPosition(target).withFeedForward(additionalVoltage));
  }
}

package frc.robot.subsystems.Hang;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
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
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.subsystems.Hang.HangIO.ClimbIOInputs;
import org.littletonrobotics.junction.Logger;

public class HangIOReal implements HangIO {
  private final StatusSignal<Voltage> climbVoltage;
  private final StatusSignal<Current> climbTorqueCurrent;
  private final StatusSignal<Current> climbSupplyCurrent;
  private final StatusSignal<Temperature> climbTemp;
  private final Debouncer motorConnectedDebouncer = new Debouncer(0.5);
  private final StatusSignal<Angle> climbRotations;
  private final StatusSignal<AngularVelocity> climbRotationsPerSec;

  // Set up the climb motor as a brushless motor
  TalonFX climbMotor = new TalonFX(ClimberConstants.CLIMBER_MOTOR_ID, "rio");
  TalonFXConfiguration climbConfig = new TalonFXConfiguration();

  MotionMagicVoltage climbMotionMagicVoltage =
      new MotionMagicVoltage(0).withSlot(0).withUpdateFreqHz(0).withEnableFOC(true);

  public HangIOReal() {
    climbConfig.Slot0 =
        new Slot0Configs()
            .withKP(40) // TODO: change these later
            .withKD(0)
            .withKS(0.25)
            .withKV(4.4)
            .withKG(0)
            .withKA(0.25)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    MotionMagicConfigs climbMotionMagicConfigs = climbConfig.MotionMagic;

    climbMotionMagicConfigs.MotionMagicCruiseVelocity =
        2.14; // TODO: Target cruise velocity of X.XX rps
    climbMotionMagicConfigs.MotionMagicAcceleration =
        4.15; // TODO: Target acceleration of X.XX rps/s
    climbMotionMagicConfigs.MotionMagicJerk = 12; // Target jerk of XX rps/s/s

    climbConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    climbConfig.Feedback.SensorToMechanismRatio = CoralArmConstants.K_SENSOR_TO_MECHANISM;
    climbConfig.Feedback.RotorToSensorRatio = CoralArmConstants.K_ROTOR_TO_SENSOR;
    climbConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    climbConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    climbConfig.TorqueCurrent.PeakForwardTorqueCurrent = 160.0; // TODO
    climbConfig.TorqueCurrent.PeakReverseTorqueCurrent = -160.0; // TODO
    climbConfig.CurrentLimits.StatorCurrentLimit = ClimberConstants.CLIMBER_MOTOR_CURRENT_LIMIT;
    climbConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    climbConfig.CurrentLimits.SupplyCurrentLimit = 40; // TODO
    climbConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    climbVoltage = climbMotor.getMotorVoltage();
    climbTorqueCurrent = climbMotor.getTorqueCurrent();
    climbSupplyCurrent = climbMotor.getStatorCurrent();
    climbTemp = climbMotor.getDeviceTemp();
    climbRotations = climbMotor.getPosition();
    climbRotationsPerSec = climbMotor.getVelocity();

    PositionVoltage climbPositionVoltage = new PositionVoltage(0).withSlot(0).withUpdateFreqHz(0);

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        climbRotations,
        climbRotationsPerSec,
        climbVoltage,
        climbSupplyCurrent,
        climbTorqueCurrent,
        climbTemp);

    ParentDevice.optimizeBusUtilizationForAll(climbMotor);
  }

  @Override
  public void updateInputs(ClimbIOInputs inputs) {
    double entryTime = Timer.getFPGATimestamp();
    var motorStatus =
        BaseStatusSignal.refreshAll(
            climbVoltage, climbSupplyCurrent, climbTorqueCurrent, climbTemp);

    var encoderStatus = BaseStatusSignal.refreshAll(climbRotations, climbRotationsPerSec);

    inputs.climbRad = Units.rotationsToRadians(climbRotations.getValueAsDouble());
    inputs.climbRadPerSec = Units.rotationsToRadians(climbRotationsPerSec.getValueAsDouble());
    inputs.climbVoltage = climbVoltage.getValueAsDouble();
    inputs.climbTorqueCurrent = climbTorqueCurrent.getValueAsDouble();
    inputs.climbSupplyCurrent = climbSupplyCurrent.getValueAsDouble();
    inputs.climbTemp = climbTemp.getValueAsDouble();

    double exitTime = Timer.getFPGATimestamp();
    Logger.recordOutput("Input Time/Climb", exitTime - entryTime);
  }

  @Override
  public void setMotionMagicVoltage(double climbTarget, double additionalVoltage) {
    climbTarget = Units.radiansToRotations(climbTarget);
    Logger.recordOutput("Arm/Arm Target Rotations", climbTarget);
    climbMotor.setControl(
        climbMotionMagicVoltage.withPosition(climbTarget).withFeedForward(additionalVoltage));
  }

  @Override
  public void setMotionMagicVoltage(double climbTarget) {
    setMotionMagicVoltage(climbTarget, 0);
  }

  @Override
  public void setVoltage(double voltage) {
    climbMotor.setVoltage(voltage);
  }

  @Override
  public void stop() {
    climbMotor.setVoltage(0);
    climbMotor.stopMotor();
  }

  @Override
  public void setBrakeMode(boolean enabled) {
    new Thread(
            () ->
                climbMotor.setNeutralMode(
                    enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast))
        .start();
  }

  /**
   * Use to run the climber, can be set to run from 100% to -100%. Keep in mind that the direction
   * changes based on which way the winch is wound.
   *
   * @param speed motor speed from -1.0 to 1, with 0 stopping it
   */
  public void runClimb(double speed) {
    climbMotor.setVoltage(speed);
  }
}

package frc.robot.subsystems.Coral.Strafe;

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
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;
import frc.robot.RobotState;
import frc.robot.util.PhoenixUtil;
import org.littletonrobotics.junction.Logger;

public class StrafeIOReal implements StrafeIO {
  private final TalonFX talon;
  // private final CANcoder Encoder;

  private final StatusSignal<Angle> rotations;
  private final StatusSignal<AngularVelocity> rotationsPerSec;
  private final StatusSignal<Voltage> voltage;
  private final StatusSignal<Current> torqueCurrent;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Temperature> temp;
  private final StatusSignal<Double> closedLoopReference;
  private final Debouncer connectedDebouncer = new Debouncer(0.5);

  PositionVoltage positionVoltage = new PositionVoltage(0).withSlot(0).withUpdateFreqHz(0);
  MotionMagicVoltage motionMagicVoltage =
      new MotionMagicVoltage(0).withSlot(0).withUpdateFreqHz(0).withEnableFOC(true);

  DigitalInput inductionSensor = new DigitalInput(CoralStrafeConstants.LIMIT_SWITCH_DIO);

  public StrafeIOReal() {

    talon = new TalonFX(CoralStrafeConstants.K_MOTOR_PORT, Constants.CAN_BUS);

    TalonFXConfiguration strafeConfig = new TalonFXConfiguration();

    strafeConfig.Slot0 =
        new Slot0Configs()
            .withKP(5)
            .withKD(0)
            .withKA(0.01)
            .withKV(0.5)
            .withKS(0.22)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    MotionMagicConfigs strafeMotionMagicConfigs = strafeConfig.MotionMagic; // tune these
    strafeMotionMagicConfigs.MotionMagicCruiseVelocity =
        RobotState.metersToRotationsElevator(
            2.97, CoralStrafeConstants.DRUM_RADIUS_METERS); // Target cruise velocity
    strafeMotionMagicConfigs.MotionMagicAcceleration =
        RobotState.metersToRotationsElevator(
            19.07, CoralStrafeConstants.DRUM_RADIUS_METERS); // Target acceleration
    strafeMotionMagicConfigs.MotionMagicJerk =
        4 * strafeMotionMagicConfigs.MotionMagicAcceleration; // Target jerk

    strafeConfig.Feedback.SensorToMechanismRatio = CoralStrafeConstants.K_SENSOR_TO_MECHANISM;
    strafeConfig.Feedback.RotorToSensorRatio = CoralStrafeConstants.K_ROTOR_TO_SENSOR;
    strafeConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    strafeConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    strafeConfig.TorqueCurrent.PeakForwardTorqueCurrent = 160.0;
    strafeConfig.TorqueCurrent.PeakReverseTorqueCurrent = -160.0;
    strafeConfig.CurrentLimits.StatorCurrentLimit = 40;
    strafeConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    strafeConfig.CurrentLimits.SupplyCurrentLimit = 30;
    strafeConfig.CurrentLimits.SupplyCurrentLimitEnable = false;
    PhoenixUtil.tryUntilOk(5, () -> talon.getConfigurator().apply(strafeConfig));

    rotations = talon.getPosition();
    rotationsPerSec = talon.getVelocity();
    voltage = talon.getMotorVoltage();
    torqueCurrent = talon.getTorqueCurrent();
    supplyCurrent = talon.getSupplyCurrent();
    temp = talon.getDeviceTemp();
    closedLoopReference = talon.getClosedLoopReference();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        rotations,
        rotationsPerSec,
        voltage,
        torqueCurrent,
        supplyCurrent,
        temp,
        closedLoopReference);

    ParentDevice.optimizeBusUtilizationForAll(talon);
  }

  public void updateInputs(StrafeIOInputs inputs) {
    double entryTime = Timer.getFPGATimestamp();
    var status =
        BaseStatusSignal.refreshAll(
            rotations,
            rotationsPerSec,
            voltage,
            torqueCurrent,
            supplyCurrent,
            temp,
            closedLoopReference);

    inputs.meters =
        RobotState.rotationsToMetersElevator(
            rotations.getValueAsDouble(), CoralStrafeConstants.DRUM_RADIUS_METERS);
    inputs.metersPerSec =
        RobotState.rotationsToMetersElevator(
            rotationsPerSec.getValueAsDouble(), CoralStrafeConstants.DRUM_RADIUS_METERS);

    inputs.voltage = voltage.getValueAsDouble();
    inputs.torqueCurrent = torqueCurrent.getValueAsDouble();
    inputs.supplyCurrent = supplyCurrent.getValueAsDouble();
    inputs.temp = temp.getValueAsDouble();
    inputs.inductionSensor = !inductionSensor.get();
    inputs.connected = connectedDebouncer.calculate(status.isOK());
    inputs.closedLoopReference = closedLoopReference.getValueAsDouble();

    double exitTime = Timer.getFPGATimestamp();
    Logger.recordOutput("Input Time/Strafe", exitTime - entryTime);
  }

  @Override
  public void setMotionMagicVoltage(double strafeTarget, double additionalVoltageStrafe) {
    strafeTarget =
        RobotState.metersToRotationsElevator(strafeTarget, CoralStrafeConstants.DRUM_RADIUS_METERS);
    Logger.recordOutput("Arm/Strafe Target Rotations", strafeTarget);
    talon.setControl(
        motionMagicVoltage.withPosition(strafeTarget).withFeedForward(additionalVoltageStrafe));
  }

  @Override
  public void setVoltage(double voltage) {
    talon.setVoltage(voltage);
  }

  @Override
  public void resetEncoder() {
    talon.setPosition(0);
  }

  @Override
  /** Position in rotations */
  public void setEncoder(double position) {
    talon.setPosition(position);
  }

  @Override
  public void stop() {
    talon.stopMotor();
  }

  @Override
  public void setBrakeMode(boolean enabled) {
    new Thread(
            () -> talon.setNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast))
        .start();
  }
}

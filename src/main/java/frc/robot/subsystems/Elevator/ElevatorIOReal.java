package frc.robot.subsystems.Elevator;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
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
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

public class ElevatorIOReal implements ElevatorIO {
  public TalonFX followerMotor;
  public TalonFX masterMotor;

  private final TorqueCurrentFOC torqueCurrentRequest =
      new TorqueCurrentFOC(0.0).withUpdateFreqHz(0.0);
  private final PositionTorqueCurrentFOC positionTorqueCurrentRequest =
      new PositionTorqueCurrentFOC(0.0).withUpdateFreqHz(0.0);

  private final MotionMagicVoltage motionMagicVoltage =
      new MotionMagicVoltage(0.0).withUpdateFreqHz(0.0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0.0).withUpdateFreqHz(0.0);

  private final StatusSignal<Angle> positionRotations;
  private final StatusSignal<AngularVelocity> velocityRotations;

  private final StatusSignal<Voltage> followerVoltage;
  private final StatusSignal<Current> followerTorqueCurrent;
  private final StatusSignal<Current> followerSupplyCurrent;
  private final StatusSignal<Temperature> followerTemp;

  private final StatusSignal<Voltage> masterVoltage;
  private final StatusSignal<Current> masterTorqueCurrent;
  private final StatusSignal<Current> masterSupplyCurrent;
  private final StatusSignal<Temperature> masterTemp;
  private final Debouncer masterConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer followerConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer encoderConnectedDebouncer = new Debouncer(0.5);

  public ElevatorIOReal() {
    masterMotor = new TalonFX(ElevatorConstants.CLIMB_RIGHT_MOTOR, "649-Robot-CANivore");
    followerMotor = new TalonFX(ElevatorConstants.CLIMB_LEFT_MOTOR, "649-Robot-CANivore");

    positionRotations = masterMotor.getPosition();
    velocityRotations = masterMotor.getVelocity();

    followerVoltage = followerMotor.getMotorVoltage();
    followerTorqueCurrent = followerMotor.getTorqueCurrent();
    followerSupplyCurrent = followerMotor.getSupplyCurrent();
    followerTemp = followerMotor.getDeviceTemp();

    masterVoltage = masterMotor.getMotorVoltage();
    masterTorqueCurrent = masterMotor.getTorqueCurrent();
    masterSupplyCurrent = masterMotor.getStatorCurrent();
    masterTemp = masterMotor.getDeviceTemp();

    TalonFXConfiguration config = new TalonFXConfiguration();

    config.MotorOutput.NeutralMode = NeutralModeValue.Brake; // change to brake for comp.
    config.Slot0 =
        new Slot0Configs()
            .withKP(0.55)
            .withKI(0)
            .withKD(0.22)
            .withKS(0.2)
            .withKV(1.5)
            .withKA(0.01)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    config.Feedback.SensorToMechanismRatio = 12.0;
    config.TorqueCurrent.PeakForwardTorqueCurrent = 120.0;
    config.TorqueCurrent.PeakReverseTorqueCurrent = -120.0;
    config.CurrentLimits.StatorCurrentLimit = 100.0;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 40.0;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    double max_vel = RobotState.metersToRotationsElevator(0.9, ElevatorConstants.drumRadiusMeters);
    double max_acc =
        RobotState.metersToRotationsElevator(42.19, ElevatorConstants.drumRadiusMeters);

    MotionMagicConfigs elevatorMotionMagicConfigs = config.MotionMagic;
    elevatorMotionMagicConfigs.MotionMagicCruiseVelocity =
        max_vel; // Target cruise velocity of 80 rps
    elevatorMotionMagicConfigs.MotionMagicAcceleration =
        max_acc; // Target acceleration of 160 rps/s (0.5 seconds)
    elevatorMotionMagicConfigs.MotionMagicJerk = 1600; // Target jerk of 1600 rps/s/s (0.1 seconds)
    masterMotor.getConfigurator().apply(config);

    followerMotor.setNeutralMode(NeutralModeValue.Coast);

    followerMotor.setControl(new Follower(masterMotor.getDeviceID(), false).withUpdateFreqHz(0));

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        positionRotations,
        velocityRotations,
        followerVoltage,
        followerTorqueCurrent,
        followerSupplyCurrent,
        followerTemp,
        masterVoltage,
        masterTorqueCurrent,
        masterSupplyCurrent,
        masterTemp);
    // ParentDevice.optimizeBusUtilizationForAll(followerMotor, masterMotor);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    var followerStatus =
        BaseStatusSignal.refreshAll(
            followerVoltage, followerTorqueCurrent, followerSupplyCurrent, followerTemp);
    var masterStatus =
        BaseStatusSignal.refreshAll(
            masterVoltage, masterTorqueCurrent, masterSupplyCurrent, masterTemp);

    var encoderStatus = BaseStatusSignal.refreshAll(positionRotations, velocityRotations);

    double entryTime = Timer.getFPGATimestamp();

    inputs.encoderConnected = encoderConnectedDebouncer.calculate(encoderStatus.isOK());
    inputs.positionMeters =
        RobotState.rotationsToMetersElevator(
            positionRotations.getValueAsDouble(), ElevatorConstants.drumRadiusMeters);
    inputs.velocityMetersPerSec =
        RobotState.rotationsToMetersElevator(
            velocityRotations.getValueAsDouble(), ElevatorConstants.drumRadiusMeters);

    inputs.masterConnected = masterConnectedDebouncer.calculate(masterStatus.isOK());
    inputs.appliedVolts = masterVoltage.getValueAsDouble();
    inputs.torqueCurrentAmps = masterTorqueCurrent.getValueAsDouble();
    inputs.supplyCurrentAmps = masterSupplyCurrent.getValueAsDouble();
    inputs.tempCelsius = masterTemp.getValueAsDouble();

    inputs.followerConnected = followerConnectedDebouncer.calculate(followerStatus.isOK());
    inputs.followerAppliedVolts = followerVoltage.getValueAsDouble();
    inputs.followerTorqueCurrentAmps = followerTorqueCurrent.getValueAsDouble();
    inputs.followerSupplyCurrentAmps = followerSupplyCurrent.getValueAsDouble();
    inputs.followerTempCelsius = followerTemp.getValueAsDouble();

    double exitTime = Timer.getFPGATimestamp();
    Logger.recordOutput("Input Time/Elevator", exitTime - entryTime);
  }

  // @Override
  // @Deprecated(forRemoval = true)
  // public void setProfiledMotionMagicTorque(double elevatorTargetMeters, double additionalCurrent)
  // {
  //   var elevatorTargetRotations =
  //       RobotState.metersToRotationsElevator(
  //           elevatorTargetMeters, ElevatorConstants.drumRadiusMeters);
  //   Logger.recordOutput("Elevator/TargetPositionRotations", elevatorTargetRotations);
  //   masterMotor.setControl(
  //       positionTorqueCurrentRequest
  //           .withPosition(elevatorTargetRotations)
  //           .withFeedForward(additionalCurrent));
  // }

  // @Override
  // @Deprecated(forRemoval = true)
  // public void setProfiledMotionMagicTorque(double elevatorTargetMeters) {
  //   setProfiledMotionMagicTorque(elevatorTargetMeters, 0);
  // }

  public void setProfiledMotionMagicVoltage(double elevatorTargetMeters, double additionalVoltage) {
    var elevatorTargetRotations =
        RobotState.metersToRotationsElevator(
            elevatorTargetMeters, ElevatorConstants.drumRadiusMeters);
    Logger.recordOutput("Elevator/TargetPositionRotations", elevatorTargetRotations);
    masterMotor.setControl(
        motionMagicVoltage
            .withPosition(elevatorTargetRotations)
            .withFeedForward(additionalVoltage));
    followerMotor.setControl(new Follower(masterMotor.getDeviceID(), false));
  }

  public void setProfiledMotionMagicVoltage(double elevatorTargetMeters) {
    setProfiledMotionMagicVoltage(elevatorTargetMeters, 0);
  }

  @Override
  public void resetEncoder() {
    masterMotor.setPosition(0.0);
  }

  @Override
  public void setVoltage(double voltage) {
    masterMotor.setControl(voltageRequest.withOutput(voltage));
    followerMotor.setControl(new Follower(masterMotor.getDeviceID(), false));
  }

  @Override
  public void setTorqueAmps(double current) {
    masterMotor.setControl(torqueCurrentRequest.withOutput(current));
    followerMotor.setControl(new Follower(masterMotor.getDeviceID(), false));
  }

  @Override
  public void stop() {
    masterMotor.stopMotor();
    followerMotor.setControl(new Follower(masterMotor.getDeviceID(), false));
  }

  @Override
  public void setBrakeMode(boolean enabled) {
    new Thread(
            () -> {
              masterMotor.setNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast);
            })
        .start();
  }
}

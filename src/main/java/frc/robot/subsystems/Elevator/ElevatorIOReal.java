package frc.robot.subsystems.Elevator;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import frc.robot.Constants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

public class ElevatorIOReal implements ElevatorIO {
  public TalonFX followerMotor;
  public TalonFX masterMotor;

  private final DoubleSolenoid gearboxSolenoid =
      new DoubleSolenoid(
          PneumaticsModuleType.REVPH,
          Constants.Hang.FWD_SOLENOID_PORT,
          Constants.Hang.REV_SOLENOID_PORT);
  public Compressor compressor = new Compressor(PneumaticsModuleType.REVPH);

  private final TorqueCurrentFOC torqueCurrentRequest =
      new TorqueCurrentFOC(0.0).withUpdateFreqHz(0.0);
  private final PositionTorqueCurrentFOC positionTorqueCurrentRequest =
      new PositionTorqueCurrentFOC(0.0).withUpdateFreqHz(0.0);
  private final VoltageOut voltageRequest = new VoltageOut(0.0).withUpdateFreqHz(0.0);

  private final StatusSignal<Angle> positionRotations = masterMotor.getPosition();
  private final StatusSignal<AngularVelocity> velocityRotations = masterMotor.getVelocity();

  private final StatusSignal<Voltage> followerVoltage = followerMotor.getMotorVoltage();
  private final StatusSignal<Current> followerTorqueCurrent = followerMotor.getTorqueCurrent();
  private final StatusSignal<Current> followerSupplyCurrent = followerMotor.getSupplyCurrent();
  private final StatusSignal<Temperature> followerTemp = followerMotor.getDeviceTemp();

  private final StatusSignal<Voltage> masterVoltage = masterMotor.getMotorVoltage();
  private final StatusSignal<Current> masterTorqueCurrent = masterMotor.getTorqueCurrent();
  private final StatusSignal<Current> masterSupplyCurrent = masterMotor.getStatorCurrent();
  private final StatusSignal<Temperature> masterTemp = masterMotor.getDeviceTemp();

  public ElevatorIOReal() {
    masterMotor = new TalonFX(ElevatorConstants.CLIMB_RIGHT_MOTOR, "649-Robot-CANivore");
    followerMotor = new TalonFX(ElevatorConstants.CLIMB_LEFT_MOTOR, "649-Robot-CANivore");

    followerMotor.setControl(new Follower(masterMotor.getDeviceID(), false));

    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast; // change to brake for comp.
    config.Slot0 = new Slot0Configs().withKP(1).withKI(0).withKD(0);
    config.Feedback.SensorToMechanismRatio = 12.0; // TODO: make this a constant in fil
    config.TorqueCurrent.PeakForwardTorqueCurrent = 120.0;
    config.TorqueCurrent.PeakReverseTorqueCurrent = -120.0;
    config.CurrentLimits.StatorCurrentLimit = 100.0;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 40.0;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    // var config2 = new TalonFXConfiguration();
    // config2.CurrentLimits.StatorCurrentLimit = 160.0;
    // config2.CurrentLimits.SupplyCurrentLimit = 40.0;
    // config2.CurrentLimits.SupplyCurrentLimitEnable = true;
    // config2.CurrentLimits.StatorCurrentLimitEnable = true;
    // config2.Feedback.SensorToMechanismRatio = 1;

    // config2.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    // leftMotor.getConfigurator().apply(config);
    masterMotor.getConfigurator().apply(config);

    // leftMotor.setNeutralMode(NeutralModeValue.Brake);
    // rightMotor.setNeutralMode(NeutralModeValue.Brake); // SHOULD BE BRAKE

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
    ParentDevice.optimizeBusUtilizationForAll(followerMotor, masterMotor);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    BaseStatusSignal.refreshAll(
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

    inputs.positionMeters =
        RobotState.rotationsToMetersElevator(
            positionRotations.getValueAsDouble(), ElevatorConstants.drumRadiusMeters);
    inputs.velocityMetersPerSec =
        RobotState.rotationsToMetersElevator(
            velocityRotations.getValueAsDouble(), ElevatorConstants.drumRadiusMeters);

    inputs.appliedVolts = masterVoltage.getValueAsDouble();
    inputs.torqueCurrentAmps = masterTorqueCurrent.getValueAsDouble();
    inputs.supplyCurrentAmps = masterSupplyCurrent.getValueAsDouble();
    inputs.tempCelsius = masterTemp.getValueAsDouble();

    inputs.followerAppliedVolts = followerVoltage.getValueAsDouble();
    inputs.followerTorqueCurrentAmps = followerTorqueCurrent.getValueAsDouble();
    inputs.followerSupplyCurrentAmps = followerSupplyCurrent.getValueAsDouble();
    inputs.followerTempCelsius = followerTemp.getValueAsDouble();
  }

  @Override
  public void setProfiledMotionMagicTorque(double elevatorTargetMeters, double additionalCurrent) {
    var elevatorTargetRotations =
        RobotState.metersToRotationsElevator(
            elevatorTargetMeters, ElevatorConstants.drumRadiusMeters);
    Logger.recordOutput("Elevator/TargetPositionRotations", elevatorTargetRotations);
    masterMotor.setControl(
        positionTorqueCurrentRequest
            .withPosition(elevatorTargetRotations)
            .withFeedForward(additionalCurrent));
  }

  @Override
  public void setProfiledMotionMagicTorque(double elevatorTargetMeter) {
    setProfiledMotionMagicTorque(elevatorTargetMeter, 0);
  }

  @Override
  public void resetLeftEncoder() {
    followerMotor.setPosition(0.0);
  }

  @Override
  public void resetRightEncoder() {
    masterMotor.setPosition(0.0);
  }

  @Override
  public void setVoltage(double voltage) {
    masterMotor.setControl(voltageRequest.withOutput(voltage));
  }
}

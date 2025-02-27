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
import edu.wpi.first.wpilibj.RobotState;
import frc.robot.Constants.ElevatorConstants;

public class ElevatorIOReal implements ElevatorIO {
  public TalonFX leftMotor; 
  public TalonFX rightMotor; 

  private final TorqueCurrentFOC torqueCurrentRequest =
        new TorqueCurrentFOC(0.0).withUpdateFreqHz(0.0);
  private final PositionTorqueCurrentFOC positionTorqueCurrentRequest =
      new PositionTorqueCurrentFOC(0.0).withUpdateFreqHz(0.0);
  private final VoltageOut voltageRequest = new VoltageOut(0.0).withUpdateFreqHz(0.0);

  private final StatusSignal<Angle> positionRotations = rightMotor.getPosition();
  private final StatusSignal<AngularVelocity> velocityRotations = rightMotor.getVelocity();

  private final StatusSignal<Voltage> leftVoltage = leftMotor.getMotorVoltage();
  private final StatusSignal<Current> leftStatorCurrent = leftMotor.getStatorCurrent();
  private final StatusSignal<Current> leftSupplyCurrent = leftMotor.getSupplyCurrent();
  private final StatusSignal<Temperature> leftTemp = leftMotor.getDeviceTemp();

  private final StatusSignal<Voltage> rightVoltage = rightMotor.getMotorVoltage();
  private final StatusSignal<Current> rightStatorCurrent = rightMotor.getStatorCurrent();
  private final StatusSignal<Current> rightSupplyCurrent = rightMotor.getStatorCurrent();
  private final StatusSignal<Temperature> rightTemp = rightMotor.getDeviceTemp();

  public ElevatorIOReal() {
    rightMotor = new TalonFX(ElevatorConstants.CLIMB_RIGHT_MOTOR, "649-Robot-CANivore");
    leftMotor = new TalonFX(ElevatorConstants.CLIMB_LEFT_MOTOR, "649-Robot-CANivore");

    leftMotor.setControl(new Follower(leftMotor.getDeviceID(), true));

    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Slot0 = new Slot0Configs().withKP(0).withKI(0).withKD(0);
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
    rightMotor.getConfigurator().apply(config);

    // leftMotor.setNeutralMode(NeutralModeValue.Brake);
    // rightMotor.setNeutralMode(NeutralModeValue.Brake); // SHOULD BE BRAKE

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        positionRotations,
        velocityRotations,
        leftVoltage,
        leftStatorCurrent,
        leftSupplyCurrent,
        leftTemp,
        rightVoltage,
        rightStatorCurrent,
        rightSupplyCurrent,
        rightTemp);
    ParentDevice.optimizeBusUtilizationForAll(leftMotor, rightMotor);
  }

  @Override
  public void resetLeftEncoder() {
    leftMotor.setPosition(0.0);
  }

  @Override
  public void resetRightEncoder() {
    rightMotor.setPosition(0.0);
  }

  @Override
  public void setVoltage(double voltage) {
    rightMotor.setControl(voltageRequest.withOutput(voltage));
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        positionRotations,
        velocityRotations,
        leftVoltage,
        leftStatorCurrent,
        leftSupplyCurrent,
        leftTemp,
        rightVoltage,
        rightStatorCurrent,
        rightSupplyCurrent,
        rightTemp
    );
    
    // inputs.positionMeters = RobotState. positionRotations.getValueAsDouble()
  }
}

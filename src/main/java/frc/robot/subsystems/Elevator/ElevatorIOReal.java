package frc.robot.subsystems.Elevator;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.ElevatorConstants;

public class ElevatorIOReal implements ElevatorIO {
  public TalonFX leftMotor = new TalonFX(ElevatorConstants.CLIMB_LEFT_MOTOR, "649-Robot-CANivore");
  public TalonFX rightMotor =
      new TalonFX(ElevatorConstants.CLIMB_RIGHT_MOTOR, "649-Robot-CANivore");

  private VoltageOut leftVoltageOut = new VoltageOut(0.0).withEnableFOC(true);
  private VoltageOut rightVoltageOut = new VoltageOut(0.0).withEnableFOC(true);

  private final StatusSignal<Angle> leftPosition = leftMotor.getPosition();
  private final StatusSignal<AngularVelocity> leftVelocity = leftMotor.getVelocity();
  private final StatusSignal<Voltage> leftVoltage = leftMotor.getMotorVoltage();
  private final StatusSignal<Current> leftStatorCurrent = leftMotor.getStatorCurrent();
  private final StatusSignal<Current> leftSupplyCurrent = leftMotor.getSupplyCurrent();
  private final StatusSignal<Temperature> leftTemp = leftMotor.getDeviceTemp();
  private final StatusSignal<Angle> rightPosition = rightMotor.getPosition();
  private final StatusSignal<AngularVelocity> rightVelocity = rightMotor.getVelocity();
  private final StatusSignal<Voltage> rightVoltage = rightMotor.getMotorVoltage();
  private final StatusSignal<Current> rightStatorCurrent = rightMotor.getStatorCurrent();
  private final StatusSignal<Current> rightSupplyCurrent = rightMotor.getStatorCurrent();

  private final StatusSignal<Temperature> rightTemp = rightMotor.getDeviceTemp();

  public ElevatorIOReal() {
    var config = new TalonFXConfiguration();
    config.CurrentLimits.StatorCurrentLimit = 50.0;
    config.CurrentLimits.SupplyCurrentLimit = 40.0;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.Feedback.SensorToMechanismRatio = 1;
    leftMotor.getConfigurator().apply(config);
    rightMotor.getConfigurator().apply(config);

    leftMotor.setNeutralMode(NeutralModeValue.Brake);
    rightMotor.setNeutralMode(NeutralModeValue.Brake); // SHOULD BE BRAKE
    rightMotor.setInverted(true);

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        leftPosition,
        leftVelocity,
        leftVoltage,
        leftStatorCurrent,
        leftSupplyCurrent,
        leftTemp,
        rightPosition,
        rightVelocity,
        rightVoltage,
        rightStatorCurrent,
        rightSupplyCurrent,
        rightTemp);
    leftMotor.optimizeBusUtilization();
    rightMotor.optimizeBusUtilization();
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
  public void leftSetVoltage(double voltage) {
    leftMotor.setControl(leftVoltageOut.withOutput(voltage));
  }

  @Override
  public void rightSetVoltage(double voltage) {
    rightMotor.setControl(rightVoltageOut.withOutput(voltage));
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        leftPosition,
        leftVelocity,
        leftVoltage,
        leftStatorCurrent,
        leftSupplyCurrent,
        leftTemp,
        rightPosition,
        rightVelocity,
        rightVoltage,
        rightStatorCurrent,
        rightSupplyCurrent,
        rightTemp);

    inputs.leftCarriagePos =
        leftPosition.getValueAsDouble() // this returns in rotations.
            * 2
            * Math.PI
            * ElevatorConstants.drumRadiusMeters
            / ElevatorConstants.kMotorGearing;

    inputs.rightCarriagePos =
        rightPosition.getValueAsDouble()
            * 2
            * Math.PI
            * ElevatorConstants.drumRadiusMeters
            / ElevatorConstants.kMotorGearing;

    inputs.carriagePositionMeters = new double[] {inputs.leftCarriagePos, inputs.rightCarriagePos};
    inputs.secondStagePositionMeters =
        ((inputs.carriagePositionMeters[0] + inputs.carriagePositionMeters[1]) / 2)
                > Units.inchesToMeters(11.375)
            ? ((inputs.carriagePositionMeters[0] + inputs.carriagePositionMeters[1]) / 2)
                - Units.inchesToMeters(11.375)
            : 0.0;
    inputs.elevatorVelocityMetersPerSec =
        new double[] {leftVelocity.getValueAsDouble(), rightVelocity.getValueAsDouble()};
    inputs.elevatorAppliedVolts =
        new double[] {leftVoltage.getValueAsDouble(), rightVoltage.getValueAsDouble()};
    inputs.elevatorCurrentAmpsStator =
        new double[] {leftStatorCurrent.getValueAsDouble(), rightStatorCurrent.getValueAsDouble()};
    inputs.elevatorCurrentAmpsSupply =
        new double[] {leftSupplyCurrent.getValueAsDouble(), rightSupplyCurrent.getValueAsDouble()};

    inputs.heightLimitTriggered =
        ((inputs.carriagePositionMeters[0] + inputs.carriagePositionMeters[1]) / 2.0)
            >= ElevatorConstants.SOFT_LIMIT_HEIGHT;
  }
}

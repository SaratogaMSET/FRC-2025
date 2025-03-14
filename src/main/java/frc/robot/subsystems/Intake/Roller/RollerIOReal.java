package frc.robot.subsystems.Intake.Roller;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;
import frc.robot.Constants.RollerConstants;
import org.littletonrobotics.junction.Logger;

public class RollerIOReal implements RollerIO {

  private final StatusSignal<Voltage> intakeAppliedVolts;
  private final StatusSignal<Current> intakeSupplyCurrentAmps;
  private final StatusSignal<Current> intakeTorqueCurrentAmps;
  private final StatusSignal<Temperature> intakeTemperature;

  private final StatusSignal<Voltage> feederAppliedVolts;
  private final StatusSignal<Current> feederSupplyCurrentAmps;
  private final StatusSignal<Current> feederTorqueCurrentAmps;
  private final StatusSignal<Temperature> feederTemperature;

  private final StatusSignal<AngularVelocity> angVelocityIntake;
  private final StatusSignal<AngularVelocity> angVelocityFeeder;

  TalonFX intake = new TalonFX(RollerConstants.K_INTAKE_MOTOR_PORT, "rio");
  TalonFX feeder = new TalonFX(RollerConstants.K_FEEDER_MOTOR_PORT, Constants.CAN_BUS);

  /* true when the limit switch is tripped. */
  DigitalInput mickyMouseLimitSwitch = new DigitalInput(RollerConstants.MICKEY_MOUSE_DIO);

  TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
  TalonFXConfiguration feederConfig = new TalonFXConfiguration();

  private final TorqueCurrentFOC intakeTorqueCurrentFOC =
      new TorqueCurrentFOC(0.0).withUpdateFreqHz(0.0);
  private final VoltageOut intakeVoltage = new VoltageOut(0.0).withUpdateFreqHz(0.0);

  private final TorqueCurrentFOC feederTorqueCurrentFOC =
      new TorqueCurrentFOC(0.0).withUpdateFreqHz(0.0);
  private final VoltageOut feederVoltage = new VoltageOut(0.0).withUpdateFreqHz(0.0);

  private final Debouncer intakeConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer feederConnectedDebouncer = new Debouncer(0.5);

  public RollerIOReal() {
    intakeConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    intakeConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    intakeConfig.TorqueCurrent.PeakForwardTorqueCurrent = 160.0;
    intakeConfig.TorqueCurrent.PeakReverseTorqueCurrent = -160.0;
    intakeConfig.CurrentLimits.StatorCurrentLimit = 160.0;
    intakeConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    intakeConfig.CurrentLimits.SupplyCurrentLimit = 30;
    intakeConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    feederConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    feederConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    feederConfig.TorqueCurrent.PeakForwardTorqueCurrent = 160.0;
    feederConfig.TorqueCurrent.PeakReverseTorqueCurrent = -160.0;
    feederConfig.CurrentLimits.StatorCurrentLimit = 160.0;
    feederConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    feederConfig.CurrentLimits.SupplyCurrentLimit = 30;
    feederConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    // intake.setControl(new StaticBrake());
    intake.getConfigurator().apply(intakeConfig);
    // feeder.setControl(new StaticBrake());
    feeder.getConfigurator().apply(feederConfig);

    intakeAppliedVolts = intake.getMotorVoltage();
    intakeSupplyCurrentAmps = intake.getSupplyCurrent();
    intakeTorqueCurrentAmps = intake.getTorqueCurrent();
    intakeTemperature = intake.getDeviceTemp();
    angVelocityIntake = intake.getVelocity();

    feederAppliedVolts = feeder.getMotorVoltage();
    feederSupplyCurrentAmps = feeder.getSupplyCurrent();
    feederTorqueCurrentAmps = feeder.getTorqueCurrent();
    feederTemperature = feeder.getDeviceTemp();
    angVelocityFeeder = feeder.getVelocity();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        intakeAppliedVolts,
        intakeSupplyCurrentAmps,
        intakeTorqueCurrentAmps,
        intakeTemperature,
        feederAppliedVolts,
        feederSupplyCurrentAmps,
        feederTorqueCurrentAmps,
        feederTemperature,
        angVelocityFeeder,
        angVelocityIntake);
    // ParentDevice.optimizeBusUtilizationForAll(intake, feeder);
  }

  @Override
  public void updateInputs(RollerIOInputs inputs) {

    double entryTime = Timer.getFPGATimestamp();

    var intakeStatus =
        BaseStatusSignal.refreshAll(
            intakeAppliedVolts,
            intakeSupplyCurrentAmps,
            intakeTorqueCurrentAmps,
            intakeTemperature,
            angVelocityIntake);

    var feederStatus =
        BaseStatusSignal.refreshAll(
            feederAppliedVolts,
            feederSupplyCurrentAmps,
            feederTorqueCurrentAmps,
            feederTemperature,
            angVelocityFeeder);

    inputs.intakeVoltage = intakeAppliedVolts.getValueAsDouble();
    inputs.feederVoltage = feederAppliedVolts.getValueAsDouble();

    inputs.intakeTorqueCurrent = intakeTorqueCurrentAmps.getValueAsDouble();
    inputs.feederTorqueCurrent = feederTorqueCurrentAmps.getValueAsDouble();

    inputs.intakeSupplyCurrent = intakeSupplyCurrentAmps.getValueAsDouble();
    inputs.feederSupplyCurrent = feederSupplyCurrentAmps.getValueAsDouble();

    inputs.intakeTemp = intakeTemperature.getValueAsDouble();
    inputs.feederTemp = feederTemperature.getValueAsDouble();

    inputs.angVelocityIntakeRadsPerSec = angVelocityIntake.getValueAsDouble();
    inputs.angVelocityFeederRadsPerSec = angVelocityFeeder.getValueAsDouble();

    inputs.mickyMouseLimitSwitch = mickyMouseLimitSwitch.get();
    inputs.intakeConnected = intakeConnectedDebouncer.calculate(intakeStatus.isOK());
    inputs.feederConnected = feederConnectedDebouncer.calculate(feederStatus.isOK());

    double exitTime = Timer.getFPGATimestamp();
    Logger.recordOutput("Input Time/Roller", exitTime - entryTime);
  }

  @Override
  public void setIntakeVoltage(double voltage) {
    intake.setControl(intakeVoltage.withOutput(voltage));
  }

  @Override
  public void setIntakeAmps(double amps) {
    intake.setControl(intakeTorqueCurrentFOC.withOutput(amps));
  }

  @Override
  public void setFeederVoltage(double voltage) {
    feeder.setControl(feederVoltage.withOutput(voltage));
  }

  @Override
  public void setBrakeModeFeeder(boolean enabled) {
    new Thread(
            () -> feeder.setNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast))
        .start();
  }

  @Override
  public void setBrakeModeIntake(boolean enabled) {
    new Thread(
            () -> intake.setNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast))
        .start();
  }

  @Override
  public void setFeederAmps(double amps) {
    feeder.setControl(feederTorqueCurrentFOC.withOutput(amps));
  }

  public void setFeederMode(boolean brake) {
    if (brake) {
      feeder.setControl(new StaticBrake());
    } else {
      // TODO Fix this to be coast
      feeder.setControl(new CoastOut());
    }
  }

  @Override
  public void setIntakeMode(boolean brake) {
    if (brake) {
      feederConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    } else {
      feederConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    }
  }
}

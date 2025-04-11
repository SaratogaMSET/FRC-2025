package frc.robot.subsystems.Hang;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants.HangConstants;
import org.littletonrobotics.junction.Logger;

public class HangIOReal implements HangIO {

  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> supplyCurrentAmps;
  private final StatusSignal<Current> torqueCurrentAmps;
  private final StatusSignal<Temperature> temperature;

  private final StatusSignal<AngularVelocity> angVelocity;
  private final StatusSignal<Angle> positionRotations;

  TalonFX hang = new TalonFX(HangConstants.K_MOTOR_PORT, "rio");

  TalonFXConfiguration hangConfig = new TalonFXConfiguration();

  private final TorqueCurrentFOC torqueCurrentFOC = new TorqueCurrentFOC(0.0).withUpdateFreqHz(0.0);
  private final VoltageOut voltageOut = new VoltageOut(0.0).withUpdateFreqHz(0.0);

  private final Debouncer connectedDebouncer = new Debouncer(0.5);

  public HangIOReal() {
    hangConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    hangConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    hangConfig.TorqueCurrent.PeakForwardTorqueCurrent = 160.0;
    hangConfig.TorqueCurrent.PeakReverseTorqueCurrent = -160.0;
    hangConfig.CurrentLimits.StatorCurrentLimit = 160.0;
    hangConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    hangConfig.CurrentLimits.SupplyCurrentLimit = 30;
    hangConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    hang.getConfigurator().apply(hangConfig);

    appliedVolts = hang.getMotorVoltage();
    supplyCurrentAmps = hang.getSupplyCurrent();
    torqueCurrentAmps = hang.getTorqueCurrent();
    temperature = hang.getDeviceTemp();
    positionRotations = hang.getPosition();
    angVelocity = hang.getVelocity();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        appliedVolts,
        supplyCurrentAmps,
        torqueCurrentAmps,
        temperature,
        positionRotations,
        angVelocity);
    ParentDevice.optimizeBusUtilizationForAll(hang);
  }

  @Override
  public void updateInputs(HangIOInputs inputs) {

    double entryTime = Timer.getFPGATimestamp();

    var status =
        BaseStatusSignal.refreshAll(
            appliedVolts,
            supplyCurrentAmps,
            torqueCurrentAmps,
            temperature,
            positionRotations,
            angVelocity);

    inputs.voltage = appliedVolts.getValueAsDouble();
    inputs.supplyCurrent = supplyCurrentAmps.getValueAsDouble();
    inputs.torqueCurrent = torqueCurrentAmps.getValueAsDouble();
    inputs.temp = temperature.getValueAsDouble();
    inputs.radians = Units.rotationsToRadians(positionRotations.getValueAsDouble());
    inputs.radiansVelocity = Units.rotationsToRadians(angVelocity.getValueAsDouble());
    inputs.connected = connectedDebouncer.calculate(status.isOK());

    double exitTime = Timer.getFPGATimestamp();
    Logger.recordOutput("Input Time/Roller", exitTime - entryTime);
  }

  @Override
  public void setVoltage(double voltage) {
    hang.setControl(voltageOut.withOutput(voltage));
  }

  @Override
  public void setAmps(double amps) {
    hang.setControl(torqueCurrentFOC.withOutput(amps));
  }

  @Override
  public void setBrakeMode(boolean enabled) {
    new Thread(() -> hang.setNeutralMode(enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast))
        .start();
  }

  @Override
  public void stop() {
    hang.setControl(voltageOut.withOutput(0));
    hang.stopMotor();
  }

  @Override
  public void resetEncoder() {
    hang.setPosition(0.0);
  }
}

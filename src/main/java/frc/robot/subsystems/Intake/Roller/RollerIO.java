package frc.robot.subsystems.Intake.Roller;

import org.littletonrobotics.junction.AutoLog;

public interface RollerIO {
  @AutoLog
  public static class RollerIOInputs {
    public double intakeTemp = 0.0;
    public double feederTemp = 0.0;

    public double intakeVoltage = 0.0;
    public double feederVoltage = 0.0;

    public double intakeTorqueCurrent = 0.0;
    public double intakeSupplyCurrent = 0.0;

    public double feederTorqueCurrent = 0.0;
    public double feederSupplyCurrent = 0.0;

    public boolean mickyMouseLimitSwitch = false;

    public double angVelocityIntakeRadsPerSec = 0.0;
    public double angVelocityFeederRadsPerSec = 0.0;
    public boolean intakeConnected;
    public boolean feederConnected;
  }

  public default void updateInputs(RollerIOInputs inputs) {}

  public default void setIntakeVoltage(double voltage) {}

  public default void setFeederVoltage(double voltage) {}

  public default void setBrakeModeFeeder(boolean enabled) {}

  public default void setBrakeModeIntake(boolean enabled) {}

  public default void setIntakeAmps(double amps) {}

  public default void setFeederAmps(double amps) {}

  public default void setIntakeMode(boolean brake) {}
}

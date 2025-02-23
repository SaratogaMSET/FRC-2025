package frc.robot.subsystems.Intake.Roller;

import org.littletonrobotics.junction.AutoLog;

public interface RollerIO {
  @AutoLog
  public static class RollerIOInputs {
    public double intakeTemp = 0.0;
    public double feederTemp = 0.0;

    public double intakeVoltage = 0.0;
    public double feederVoltage = 0.0;

    public double intakeCurrent = 0.0;
    public double feederCurrentStator = 0.0;
    public double feederCurrentSupply = 0.0;

    public boolean groundIntakeIR = false;
    public double mickeyMouseRads = 0.0; // TODO: I'll think about this. Is this

    public double angVelocityIntakeRadsPerSec = 0.0;
    public double angVelocityFeederRadsPerSec = 0.0;
  }

  public default void updateInputs(RollerIOInputs inputs) {}

  public default void setIntakeVoltage(double voltage) {}

  public default void setFeederVoltage(double voltage) {}

  public default void setIntakeMode(boolean brake) {}
}

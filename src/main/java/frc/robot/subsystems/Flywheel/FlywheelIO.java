package frc.robot.subsystems.Flywheel;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelIO {
  @AutoLog
  public static class FlywheelIOInputs {

    public double voltage = 0.0;
    // public double getInputVoltage() {
    //   return getInput(0);
    // }

    public double current = 0.0;

    // public double getCurrent(double speedRadiansPerSec, double voltageInputVolts) {
    //   return -1.0 / KvRadPerSecPerVolt / rOhms * speedRadiansPerSec + 1.0 / rOhms *
    // voltageInputVolts;

    public double angVelocityRadians = 0.0;
  }

  public default void updateInputs(FlywheelIOInputs inputs) {}

  public default void setVoltage(double voltage) {}
}

package frc.robot.subsystems.Hang;

import org.littletonrobotics.junction.AutoLog;

public interface HangIO {
  @AutoLog
  public static class HangIOInputs {
    public double temp = 0.0;
    public double voltage = 0.0;

    public double torqueCurrent = 0.0;
    public double supplyCurrent = 0.0;

    public double radians = 0.0;
    public double radsVelocity = 0.0;

    public boolean connected;
    public double radiansVelocity;
  }

  public default void updateInputs(HangIOInputs inputs) {}

  public default void setVoltage(double voltage) {}

  public default void setAmps(double amps) {}

  public default void setBrakeMode(boolean enabled) {}

  public default void stop() {}

  public default void resetEncoder() {}
}

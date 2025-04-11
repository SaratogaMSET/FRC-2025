package frc.robot.subsystems.Hang;

public class HangIOSim implements HangIO {

  public HangIOSim() {}

  public void updateInputs(HangIOInputs inputs) {
    inputs.temp = 1.0;
    inputs.voltage = 2.0;
    inputs.torqueCurrent = 3.0;
    inputs.supplyCurrent = 4.0;
    inputs.rotations = 5.0;
    inputs.rotationsVelocity = 6.0;
    inputs.connected = true;
  }

  public void setVoltage(double voltage) {}

  public void setAmps(double amps) {}

  public void setBrakeMode(boolean enabled) {}

  public void stop() {}

  public void resetEncoders() {}
}

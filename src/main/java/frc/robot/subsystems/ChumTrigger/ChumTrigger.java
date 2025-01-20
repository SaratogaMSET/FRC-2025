package frc.robot.subsystems.ChumTrigger;

import com.ctre.phoenix6.hardware.TalonFX;
public class ChumTrigger {
  public double voltage;
  private final TalonFX triggerMotor = new TalonFX(53, "649-Robot-CANivore");
  public void setVoltage(double left, double right) {
    voltage = 12*(right-left);
    triggerMotor.setVoltage(voltage);
  }
}

package frc.robot.subsystems.Algae;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class AlgaeSubsystem extends SubsystemBase {
  TalonFX motor1;
  TalonFX motor2;

  public AlgaeSubsystem() {
    motor1 = new TalonFX(26);
    motor2 = new TalonFX(50);
  }

  public Command runMotors(double voltage) {
    return this.run(
            () -> {
              motor1.setVoltage(-voltage);
              motor2.setVoltage(voltage);
            })
        .handleInterrupt(
            () -> {
              motor1.setVoltage(0);
              motor2.setVoltage(0);
            });
  }
}

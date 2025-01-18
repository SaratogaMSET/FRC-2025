package frc.robot.subsystems.Algae;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class AlgaeSubsystem extends SubsystemBase {
  TalonFX motor1;
  TalonFX motor2;
  public DoubleSolenoid cylinder = new DoubleSolenoid(PneumaticsModuleType.REVPH, 0, 1);
  public Compressor compressor = new Compressor(PneumaticsModuleType.REVPH);

  public AlgaeSubsystem() {
    motor1 = new TalonFX(26);
    motor2 = new TalonFX(50);
    compressor.enableDigital();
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

  @Override
  public void periodic() {
    Logger.recordOutput("Compressor", compressor.isEnabled());
  }
}

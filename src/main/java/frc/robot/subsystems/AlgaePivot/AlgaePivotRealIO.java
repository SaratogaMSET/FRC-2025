package frc.robot.subsystems.AlgaePivot;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import frc.robot.Constants;
import frc.robot.Constants.AlgaePivot;
import frc.robot.subsystems.AlgaePivot.AlgaePivotState.InputState;
import frc.robot.subsystems.AlgaePivot.AlgaePivotState.OutputState;

public class AlgaePivotRealIO implements AlgaePivotIO {

  TalonFX armMotor = new TalonFX(AlgaePivot.MOTOR_PORT, Constants.CANBus);
  CANcoder armEncoder = new CANcoder(AlgaePivot.ENCODER_PORT, Constants.CANBus);

  DoubleSolenoid clampPiston = new DoubleSolenoid(null, 0, 0);

  @Override
  public void updateAlgaePivotInputs(AlgaePivotIOInputs inputs) {}

  @Override
  public InputState getAlgaePivotState() {
    // get encoder value and reutrn it
    return null;
  }

  @Override
  public void setVoltageState(OutputState output) {
    // motor.setVoltage(output.voltage());
  }
}

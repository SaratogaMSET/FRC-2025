package frc.robot.subsystems.AlgaeArm;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import frc.robot.Constants;
import frc.robot.Constants.Arm.Hand;
import frc.robot.Constants.Arm.LowerArm;
import frc.robot.Constants.Arm.UpperArm;
import frc.robot.subsystems.AlgaeArm.ArmState.InputState.handInputState;
import frc.robot.subsystems.AlgaeArm.ArmState.InputState.lowerInputState;
import frc.robot.subsystems.AlgaeArm.ArmState.InputState.upperInputState;
import frc.robot.subsystems.AlgaeArm.ArmState.OutputState;

public class ArmRealIO implements ArmIO {

  TalonFX lowerMotor = new TalonFX(LowerArm.MOTOR_PORT, Constants.CANBus);
  CANcoder lowerEncoder = new CANcoder(LowerArm.ENCODER_PORT, Constants.CANBus);

  TalonFX upperMotor = new TalonFX(UpperArm.MOTOR_PORT, Constants.CANBus);
  CANcoder upperEncoder = new CANcoder(UpperArm.ENCODER_PORT, Constants.CANBus);

  TalonFX handMotor = new TalonFX(Hand.MOTOR_PORT, Constants.CANBus);
  CANcoder handEncoder = new CANcoder(Hand.ENCODER_PORT, Constants.CANBus);

  DoubleSolenoid clampPiston = new DoubleSolenoid(null, 0, 0);

  @Override
  public void updateLowerArmInputs(LowerArmIOInputs inputs) {}

  @Override
  public void updateUpperArmInputs(UpperArmIOInputs inputs) {}

  @Override
  public void updateHandInputs(HandIOInputs inputs) {}

  @Override
  public upperInputState getUpperState() {
    // get encoder value and reutrn it
    return null;
  }

  @Override
  public lowerInputState getLowerState() {
    // get encoder value and reutrn it
    return null;
  }

  @Override
  public handInputState getHandState() {
    // get encoder value and reutrn it
    return null;
  }

  @Override
  public void setState(OutputState output) {
    // motor.setVoltage(output.voltage());
  }
}

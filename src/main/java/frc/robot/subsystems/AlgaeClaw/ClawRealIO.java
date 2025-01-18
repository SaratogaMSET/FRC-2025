package frc.robot.subsystems.AlgaeClaw;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Constants;
import frc.robot.Constants.Claw;
// import frc.robot.subsystems.AlgaeClaw.ClawStates.InputState;
// import frc.robot.subsystems.AlgaeClaw.ClawStates.OutputState;

public class ClawRealIO implements ClawIO {
  TalonFX leftFlywheelMotor = new TalonFX(Claw.left.motorPort, Constants.CANBus);
  CANcoder leftFlywheelEncoder = new CANcoder(Claw.left.EncoderPort, Constants.CANBus);

  TalonFX rightFlywheelMotor = new TalonFX(Claw.right.motorPort, Constants.CANBus);
  CANcoder rightFlywheelEncoder = new CANcoder(Claw.right.EncoderPort, Constants.CANBus);

  // @Override
  // public InputState getState() {
  //   // get encoder value and reutrn it
  //   return null;
  // }

  // @Override
  // public void setState(OutputState output) {
  //   // motor.setVoltage(output.voltage());
  // }
}

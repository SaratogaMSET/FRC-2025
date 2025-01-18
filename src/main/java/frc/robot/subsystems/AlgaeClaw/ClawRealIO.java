package frc.robot.subsystems.AlgaeClaw;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DigitalInput;
import frc.robot.Constants;
import frc.robot.Constants.Claw;
// import frc.robot.subsystems.AlgaeClaw.ClawStates.InputState;
// import frc.robot.subsystems.AlgaeClaw.ClawStates.OutputState;

public class ClawRealIO implements ClawIO {
  TalonFX leftMotor = new TalonFX(Claw.left.motorPort, Constants.CANBus);
  CANcoder leftEncoder = new CANcoder(Claw.left.EncoderPort, Constants.CANBus);

  TalonFX rightMotor = new TalonFX(Claw.right.motorPort, Constants.CANBus);
  CANcoder rightEncoder = new CANcoder(Claw.right.EncoderPort, Constants.CANBus);

  DigitalInput clawGate = new DigitalInput(Claw.IR_GATE);

  public ClawRealIO() {}

  @Override
  /** Updates input for the roller speed, and shooter & roller IR */
  public void updateInputs(ClawIOInputs inputs) {
    inputs.clawIR = !clawGate.get();
  }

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

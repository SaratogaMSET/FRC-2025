package frc.robot.subsystems.Arm;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;

import frc.robot.Constants;
import frc.robot.Constants.Arm.LowerArm;
import frc.robot.Constants.Arm.UpperArm;
import frc.robot.subsystems.Arm.ArmState.OutputState;
import frc.robot.subsystems.Arm.ArmState.InputState.lowerInputState;
import frc.robot.subsystems.Arm.ArmState.InputState.upperInputState;

public class ArmRealIO implements ArmIO {

    TalonFX lowerMotor = new TalonFX(LowerArm.motorPort, Constants.CANBus);
    CANcoder lowerEncoder = new CANcoder(LowerArm.EncoderPort, Constants.CANBus);

    TalonFX upperMotor = new TalonFX(UpperArm.motorPort, Constants.CANBus);
    CANcoder upperEncoder = new CANcoder(UpperArm.EncoderPort, Constants.CANBus);

    @Override
    public upperInputState getUpperState() {
        //get encoder value and reutrn it
        return null;
    }

    @Override
    public lowerInputState getLowerState() {
        //get encoder value and reutrn it
        return null;
    }

    @Override
    public void setState(OutputState output) {
        //motor.setVoltage(output.voltage());
    }
    
}

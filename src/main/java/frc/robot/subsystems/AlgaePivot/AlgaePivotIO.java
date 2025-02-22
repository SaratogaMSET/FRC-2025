package frc.robot.subsystems.AlgaePivot;

import org.littletonrobotics.junction.AutoLog;

public interface AlgaePivotIO {
  @AutoLog
  public static class AlgaePivotIOInputs {
    public double currentAngleDegrees = 0.0;
    public double currentVelocityDegreesPerSecond = 0.0;

    public double currentAngleRadians = 0.0;
    public double currentVelocityRadiansPerSecond = 0.0;

    //Used in simulation
    public double voltage = 0.0;

    //Used for robot code
    public double pivotVoltage = 0.0;
    public double pivotCurrent = 0.0;
  }

  public default void updateAlgaePivotInputs(AlgaePivotIOInputs inputs) {}

  //Usd in simulation
  public AlgaePivotState.InputState getAlgaePivotState();

  public default void setVoltageState(AlgaePivotState.OutputState output){}

  //Used in robot code
  public default void setProfiled(double target, double additionalVoltage){}
  
  public default void setVoltage(double voltage){}

  public default void setProfiledMotionMagic(double target, double additionalVoltage){}

  public default void setProfiledMotionMagic(double target){}

}

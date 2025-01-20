package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import org.littletonrobotics.junction.AutoLog;

public interface ClawIO {
  // public ClawStates.InputState getState();

  // public void setState(ClawStates.OutputState output);
  @AutoLog
  public static class ClawIOInputs {
    public double rightPositionRad = 0.0;
    public double rightVelocityRadPerSec = 0.0;
    public double rightAppliedVolts = 0.0;
    public double[] rightCurrentAmps = new double[] {};

    public double leftPositionRad = 0.0;
    public double leftVelocityRadPerSec = 0.0;
    public double leftAppliedVolts = 0.0;
    public double[] leftCurrentAmps = new double[] {};

    public boolean clawIR = false;
    public boolean hasAlgae;
    
    public Value clampPistonValue;
    public Value launchPistonValue;
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(ClawIOInputs inputs) {}

  /** Run the right flywheel at the specified voltage. */
  public default void setRightVoltage(double volts) {}

  /** Run the left flywheel at the specified voltage. */
  public default void setLeftVoltage(double volts) {}

  public default void resetClampPiston() {}

  public default void shootClampPiston() {}

  public default void clampPistonDefault() {}

  public default void resetLaunchPiston() {}

  public default void shootLaunchPiston() {}

  public default void launchPistonDefault() {}

  // abstract boolean isBeamBreakBroken();
}

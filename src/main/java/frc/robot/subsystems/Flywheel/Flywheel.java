package frc.robot.subsystems.Flywheel;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Flywheel extends SubsystemBase {
  private final FlywheelIO flywheelIO;
  private final FlywheelIOInputsAutoLogged flywheelInputs = new FlywheelIOInputsAutoLogged();

  public Flywheel(FlywheelIO io) {
    this.flywheelIO = io;
  }

  @Override
  public void periodic() {
    flywheelIO.updateInputs(flywheelInputs);
    updateControllers();
    updateRobotState();
    if (this.getCurrentCommand() != null)
      Logger.recordOutput(
          "CurrentCommands/FlyWheelCommand", this.getCurrentCommand().getName());

  }

  private void updateControllers() {
    // refer to GroundIntake.java for example of implementation
  }

  public void clampedPID(double radVelocity) {
    
  }

  private void runPID(double radVelocity) {
    
  }

  public double getAngularVelocity() {
    return 0;
  }

  private void updateRobotState() {
    //add new properties to RobotState.java as needed (prob current and goal velocities)
  }

  public boolean atPosition(double radVelocity) {
    return true;
  }

  public Command setVoltageState(double voltage) {
    return null;
  }

  public Command setVelocity(double radVelocity) {
    return null;
  }
  
  public Command stopSpin() {
    return null;
  }

}

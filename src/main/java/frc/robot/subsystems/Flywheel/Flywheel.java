package frc.robot.subsystems.Flywheel;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Flywheel extends SubsystemBase {
  private final FlywheelIO flywheelIO;
  private final FlywheelIOInputsAutoLogged flywheelInputs = new FlywheelIOInputsAutoLogged();

  private final PIDController pidController =
      new PIDController(0, 0, 0); // add gains, preferably make them constants
  private final SimpleMotorFeedforward feedforward =
      new SimpleMotorFeedforward(0, 0, 0); // add gains, preferably make them constants

  public Flywheel(FlywheelIO io) {
    this.flywheelIO = io;
  }

  @Override
  public void periodic() {
    flywheelIO.updateInputs(flywheelInputs);
    Logger.processInputs(getName(), flywheelInputs);

    updateControllers();
    updateRobotState();

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/FlyWheelCommand", this.getCurrentCommand().getName());
  }

  private void updateControllers() {
    // refer to GroundIntake.java for example of implementation
  }

  private void runPID(double RPM) {

  }

  public void setVoltage(double voltage) {

  }

  public double getAngularVelocityRPM() { // need to convert from radians per second to RPM
    return 0;
  }

  private void updateRobotState() {
    // add new properties to RobotState.java as needed (prob current and goal velocities)
  }

  public boolean atPosition(double RPM) {
    return true;
  }

  public Command setVoltageState(double voltage) {
    return null;
  }

  public Command setVelocity(double RPM) {
    return null;
  }

  public Command stopSpin() {
    return null;
  }
}

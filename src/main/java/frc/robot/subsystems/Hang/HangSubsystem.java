package frc.robot.subsystems.Hang;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class HangSubsystem extends SubsystemBase {

  private final HangIO io;
  private final HangIO.HangIOInputs inputs = new HangIO.HangIOInputs();

  private final HangVisualizer visualizer = new HangVisualizer(this::getPositionRadians);

  // PID controller for position control
  private final PIDController pidController =
      new PIDController(40, 0.0, 0); // Placeholder values for kP, kI, kD

  private double targetRadians = 0.0;

  public HangSubsystem(HangIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    // Update inputs from the hardware or simulation
    io.updateInputs(inputs);

    // Log individual telemetry values
    Logger.recordOutput("HangSubsystem/PositionRadians", inputs.hangRad);
    Logger.recordOutput("HangSubsystem/VelocityRadiansPerSec", inputs.hangRadPerSec);
    Logger.recordOutput("HangSubsystem/Voltage", inputs.hangVoltage);
    Logger.recordOutput("HangSubsystem/Current", inputs.hangCurrent);
    Logger.recordOutput("HangSubsystem/PistonExtended", inputs.gearboxPistonValue);

    // Example control logic: Move to a target position using PID
    double pidOutput = pidController.calculate(inputs.hangRad, targetRadians);
    io.setVoltage(pidOutput);
  }

  /**
   * Sets a target position for the hang arm in radians.
   *
   * @param targetRadians The desired target position in radians.
   */
  public void setTargetRadians(double targetRadians) {
    this.targetRadians = targetRadians;
  }

  /** Resets the encoder to zero. Useful for calibration and establishing a home position. */
  public void resetEncoder() {
    io.setVoltage(0.0); // Ensure motor is stopped before resetting
    io.setProfiled(0.0, 0.0); // Reset profile targets
  }

  public double getPositionRadians() {
    // Get the current position in radians
    return inputs.hangRad;
  }

  public double getVelocityRadiansPerSecond() {
    // Get the current velocity in radians per second
    return inputs.hangRadPerSec;
  }

  @Override
  public void simulationPeriodic() {
    // Log simulation data manually (optional)
    Logger.recordOutput("Simulation/HangSubsystem/PositionRadians", inputs.hangRad);
    Logger.recordOutput("Simulation/HangSubsystem/VelocityRadiansPerSec", inputs.hangRadPerSec);
    visualizer.updateSim();
  }

  public void testMotion(double voltage) {
    io.setVoltage(voltage); // Simulate applying voltage to the motor
  }

  public Command moveToAngle(double targetAngleRadians) {
    // if (Constants.Hang.MIN_ANGLE_RADIANS >= targetAngleRadiansn && targetAngleRadians >=
    // Constants.Hang.MAX_ANGLE_RADIANS) {
    return this.run(
        () -> {
          double volts = pidController.calculate(inputs.hangRad, targetAngleRadians);
          Logger.recordOutput("Voltage:", volts);
          io.setVoltage(volts);
        });
    // return this.run(() -> io.setVoltage(0));
  }

  public Command hangDefaultCommand() {
    return this.run(() -> io.setVoltage(0));
  }

  public void shootGearboxPiston() {
    io.setGearboxPistonState(Value.kForward);
  }
}

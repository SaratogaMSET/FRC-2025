package frc.robot.subsystems.Hang;
import frc.robot.subsystems.Hang.SensorsIOReal;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.DoubleSolenoidSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.PneumaticsModuleType;

public class HangIOSim implements HangIO {

  // Simulation parameters
  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getKrakenX60(1),
          Constants.Hang.GEAR_RATIO,
          0.0005, // Moment of inertia (kg*m^2)
          0.3, // Arm length (meters)
          Math.toRadians(-180),
          Math.toRadians(180),
          true, // Gravity compensation
          Math.toRadians(0) // Initial position
          );

    public DoubleSolenoidSim gearboxPiston = new DoubleSolenoidSim(Constants.Hang.MODULE, PneumaticsModuleType.REVPH, Constants.Hang.FWD_SOLENOID_PORT, Constants.Hang.REV_SOLENOID_PORT);

  private double appliedVoltage = 0.0; // Voltage applied to motor
  private double targetPositionRad = 0.0; // Target angular position in radians
  private static final double TIME_STEP = 0.02; // 20 ms time step
  private static final double PID_KP = 0.5; // Proportional gain for simulation PID

  @Override
  public void updateInputs(HangIOInputs inputs) {
    double torqueConstant = 0.1; // Nm per Amp for Falcon 500
    double motorTorque = sim.getCurrentDrawAmps() * torqueConstant / Constants.Hang.GEAR_RATIO;

    inputs.gearboxPistonValue = gearboxPiston.get();

    sim.update(TIME_STEP);

    // Update input values from the simulation
    inputs.hangRad = sim.getAngleRads();
    inputs.hangRadPerSec = sim.getVelocityRadPerSec();
    inputs.hangVoltage = appliedVoltage;
    inputs.hangCurrent = sim.getCurrentDrawAmps();

    inputs.gearboxPistonValue = gearboxPiston.get();

    // inputs.hangRad += appliedVoltage * 0.01; // Simplistic position update
    // inputs.hangRadPerSec = appliedVoltage * 0.1; // Simulated velocity
    // inputs.hangVoltage = appliedVoltage;
    // inputs.hangCurrent = 0.0; // Ignore current for now

    // Debugging outputs
    /**
     * System.out.println("Motor Torque (Calculated): " + motorTorque + " Nm");
     * System.out.println("Simulated Current Draw: " + sim.getCurrentDrawAmps() + " A");
     * System.out.println("Simulated Voltage: " + appliedVoltage + " V");
     * System.out.println("Simulated Angular Velocity: " + sim.getVelocityRadPerSec() + " rad/s");
     */
  }

  @Override
  public void setVoltage(double voltage) {
    // Clamp and apply voltage to the motor
    appliedVoltage = Math.max(-12.0, Math.min(12.0, voltage));
    sim.setInputVoltage(appliedVoltage);
  }

  @Override
  public void setProfiled(double target, double feedForward) {
    // Simulate Motion Magic control by setting a target position
    targetPositionRad = target;
    Logger.recordOutput("RealOutputs/Hang/TargetPositionRadians", targetPositionRad);

    double error = targetPositionRad - sim.getAngleRads();

    double pidOutput = PID_KP * error; // Simple proportional control

    // Combine PID output with feedforward and set voltage
    appliedVoltage = Math.max(-12.0, Math.min(12.0, pidOutput + feedForward));
    Logger.recordOutput("RealOutputs/Hang/TargetVoltage", appliedVoltage);

    sim.setInputVoltage(appliedVoltage);
  }

  public void setTargetAngle(double angleRadians) {
    // Directly set the target angle for simulation purposes
    targetPositionRad = angleRadians;
  }

  public void resetEncoders() {
    // Reset the simulated arm position and velocity
    sim.setState(0.0, 0.0);
    appliedVoltage = 0.0;
  }

  @Override
  public void setGearboxPistonState(Value value) {
    gearboxPiston.set(value);
  }

  
}

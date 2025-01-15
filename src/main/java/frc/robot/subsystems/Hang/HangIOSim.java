package frc.robot.subsystems.Hang;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants;

public class HangIOSim implements HangIO {

    // Simulation parameters
    private final SingleJointedArmSim sim = new SingleJointedArmSim(
        DCMotor.getKrakenX60(1),
        Constants.Hang.GEAR_RATIO,
        0.05, // Moment of inertia (kg*m^2)
        0.5, // Arm length (meters)
        Math.toRadians(Constants.Hang.MIN_ANGLE_RADIANS),
        Math.toRadians(Constants.Hang.MAX_ANGLE_RADIANS),
        true, // Gravity compensation
        Math.toRadians(0) // Initial position
    );

    private double appliedVoltage = 0.0; // Voltage applied to motor
    private double targetPositionRad = 0.0; // Target angular position in radians
    private static final double TIME_STEP = 0.02; // 20 ms time step
    private static final double PID_KP = 0.5; // Proportional gain for simulation PID

    @Override
    public void updateInputs(HangIOInputs inputs) {
        sim.update(TIME_STEP);

        // Update input values from the simulation
        inputs.hangRad = sim.getAngleRads();
        inputs.hangRadPerSec = sim.getVelocityRadPerSec();
        inputs.hangVoltage = appliedVoltage;
        inputs.hangCurrent = sim.getCurrentDrawAmps();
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
        double error = targetPositionRad - sim.getAngleRads();
        double pidOutput = PID_KP * error; // Simple proportional control

        // Combine PID output with feedforward and set voltage
        appliedVoltage = Math.max(-12.0, Math.min(12.0, pidOutput + feedForward));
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

    public boolean isAtLimit() {
        // Check if the arm has reached its motion limits
        double angle = sim.getAngleRads();
        return angle <= Math.toRadians(Constants.Hang.MIN_ANGLE_RADIANS) ||
               angle >= Math.toRadians(Constants.Hang.MAX_ANGLE_RADIANS);
    }
}
package frc.robot.subsystems.Hang;

import frc.robot.Constants;

public class HangIOSim implements HangIO {

    private double positionRad = 0.0; // Simulated angular position in radians
    private double velocityRadPerSec = 0.0; // Simulated angular velocity in radians per second
    private double appliedVoltage = 0.0; // Applied motor voltage
    private double targetPositionRad = 0.0; // Motion Magic target position

    private static final double MOTOR_RPM_PER_VOLT = 5400.0 / 12.0; // Kraken X60 max RPM at 12V
    private static final double TORQUE_CONSTANT = 0.15; // Nm per volt, estimate for Kraken X60
    private static final double GEAR_RATIO = Constants.Hang.GEAR_RATIO;
    private static final double TIME_STEP = 0.02; // 20 ms timestep for simulation
    private static final double PID_KP = 0.5; // Proportional gain for simulation PID

    @Override
    public void updateInputs(HangIOInputs inputs) {
        // Simulate PID control for Motion Magic
        double error = targetPositionRad - positionRad; // Difference between target and current position
        double pidOutput = PID_KP * error; // Simple proportional control for simulation

        // Simulate motor speed based on PID output and applied voltage
        double motorSpeedRadPerSec = (pidOutput + appliedVoltage) * MOTOR_RPM_PER_VOLT * 2 * Math.PI / 60.0;
        velocityRadPerSec = motorSpeedRadPerSec / GEAR_RATIO;

        // Update position based on velocity
        positionRad += velocityRadPerSec * TIME_STEP;

        // Update inputs
        inputs.hangRad = positionRad;
        inputs.hangRadPerSec = velocityRadPerSec;
        inputs.hangVoltage = appliedVoltage;
    }

    @Override
    public void setVoltage(double voltage) {
        // Set the applied voltage
        appliedVoltage = Math.max(-12.0, Math.min(12.0, voltage)); // Clamp to -12V to +12V
    }

    @Override
    public void setProfiled(double target, double feedForward) {
        // Simulate Motion Magic by setting a target position
        targetPositionRad = target;
        appliedVoltage = feedForward; // Simulate feedforward contribution
    }
}
package frc.robot.subsystems.Hang;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class HangSubsystem extends SubsystemBase {

    private final HangIO io;
    private final HangIO.HangIOInputs inputs = new HangIO.HangIOInputs();

    public HangSubsystem(HangIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Update inputs from the simulation or real hardware
        io.updateInputs(inputs);

        // Example telemetry (optional)
        System.out.println("Hang Position (rad): " + inputs.hangRad);
        System.out.println("Hang Velocity (rad/sec): " + inputs.hangRadPerSec);
    }

    public void setMotionMagic(double targetRadians, double feedForwardVoltage) {
        // Set target position using Motion Magic
        io.setProfiled(targetRadians, feedForwardVoltage);
    }

    public double getPositionRadians() {
        // Get the current position in radians
        return inputs.hangRad;
    }

    public double getVelocityRadiansPerSecond() {
        // Get the current velocity in radians per second
        return inputs.hangRadPerSec;
    }
}
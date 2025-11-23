package frc.robot.subsystems.Algae.AlgaeClaw;

import org.littletonrobotics.junction.AutoLog;

public interface AlgaeClawIO {
    @AutoLog
    public static class AlgaeClawIOInputs {
        public double velocityRadPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;

        public boolean hasAlgae;
        public boolean clawIR = false;
    
    }

    /** Updates the set of loggable inputs */
    public default void updateInputs (AlgaeClawIOInputs inputs) {}
    
    /** Run the flywheels at the specified voltage */
    public default void setVoltage (double volts) {}

    public boolean getBeamBreakState();
}

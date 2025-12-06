package frc.robot.subsystems.Algae.AlgaeClaw;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants.AlgaeConstants.AlgaeClaw;

public class AlgaeClawIOSim implements AlgaeClawIO {
    private FlywheelSim sim =
        new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                DCMotor.getFalcon500(1), AlgaeClaw.CLAW_MOI, AlgaeClaw.CLAW_GEARING),
            DCMotor.getFalcon500(1));

    private double appliedVolts = 0.0;

    @Override
    public void updateInputs(AlgaeClawIOInputs inputs) {
        sim.update(0.02);

        inputs.hasAlgae = AlgaeClawVisualizer.hasAlgae();
        inputs.clawIR = !AlgaeClawVisualizer.hasAlgae();

        inputs.velocityRadPerSec = sim.getAngularVelocityRadPerSec();
        inputs.appliedVolts = sim.getInputVoltage();
        inputs.currentAmps = sim.getCurrentDrawAmps();
    }

    @Override
    public void setVoltage(double volts) {
        appliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public boolean getBeamBreakState() {
        return !AlgaeClawVisualizer.hasAlgae();
    }
}
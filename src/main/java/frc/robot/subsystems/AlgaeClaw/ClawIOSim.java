package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.simulation.DoubleSolenoidSim;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants.Claw;
// import frc.robot.subsystems.AlgaeClaw.ClawStates.InputState;
// import frc.robot.subsystems.AlgaeClaw.ClawStates.OutputState;
import frc.robot.Constants.Claw.Pneumatics.Clamp;
import frc.robot.Constants.Claw.Pneumatics.Launch;

public class ClawIOSim implements ClawIO {
  private FlywheelSim rightSim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(
              DCMotor.getFalcon500(1), Claw.CLAW_MOI, Claw.CLAW_GEARING),
          DCMotor.getFalcon500(1));

  private FlywheelSim leftSim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(
              DCMotor.getFalcon500(1), Claw.CLAW_MOI, Claw.CLAW_GEARING),
          DCMotor.getFalcon500(1));

  public DoubleSolenoidSim clampPiston =
      new DoubleSolenoidSim(Clamp.MODULE, PneumaticsModuleType.REVPH, Clamp.FWD, Clamp.REV);
  public DoubleSolenoidSim launchPiston =
      new DoubleSolenoidSim(Launch.MODULE, PneumaticsModuleType.REVPH, Launch.FWD, Launch.REV);

  public final AlgaeVisualizer algae = new AlgaeVisualizer();

  private double rightAppliedVolts = 0.0;
  private double leftAppliedVolts = 0.0;

  @Override
  public void updateInputs(ClawIOInputs inputs) {
    rightSim.update(0.02);
    leftSim.update(0.02);

    inputs.hasAlgae = algae.hasAlgae();
    inputs.clawIR = !algae.hasAlgae();

    inputs.clampPistonValue = clampPiston.get();
    inputs.launchPistonValue = launchPiston.get();

    inputs.rightVelocityRadPerSec = rightSim.getAngularVelocityRadPerSec();
    inputs.rightAppliedVolts = rightSim.getInputVoltage();
    inputs.rightCurrentAmps = rightSim.getCurrentDrawAmps();

    inputs.leftVelocityRadPerSec = leftSim.getAngularVelocityRadPerSec();
    inputs.leftAppliedVolts = leftSim.getInputVoltage();
    inputs.leftCurrentAmps = leftSim.getCurrentDrawAmps();
  }

  @Override
  public void setRightVoltage(double volts) {
    rightAppliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
    rightSim.setInputVoltage(rightAppliedVolts);
  }

  @Override
  public void setLeftVoltage(double volts) {
    leftAppliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
    leftSim.setInputVoltage(leftAppliedVolts);
  }

  @Override
  public void setClampPistonState(Value value) {
    clampPiston.set(value);
  }

  @Override
  public void setLaunchPistonState(Value value) {
    launchPiston.set(value);
  }
}

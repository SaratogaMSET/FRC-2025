package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.DoubleSolenoidSim;
import frc.robot.Constants.Claw;
// import frc.robot.subsystems.AlgaeClaw.ClawStates.InputState;
// import frc.robot.subsystems.AlgaeClaw.ClawStates.OutputState;
import frc.robot.Constants.Claw.Pneumatics.Clamp;
import frc.robot.Constants.Claw.Pneumatics.Launch;

public class ClawIOSim implements ClawIO {
  private DCMotorSim rightSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(
              DCMotor.getFalcon500(1), Claw.CLAW_MOI, Claw.CLAW_GEARING),
          DCMotor.getFalcon500(1));

  private DCMotorSim leftSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(
              DCMotor.getFalcon500(1), Claw.CLAW_MOI, Claw.CLAW_GEARING),
          DCMotor.getFalcon500(1));

  DoubleSolenoidSim clampPiston =
      new DoubleSolenoidSim(Clamp.MODULE, PneumaticsModuleType.REVPH, Clamp.FWD, Clamp.REV);
  DoubleSolenoidSim launchPiston =
      new DoubleSolenoidSim(Launch.MODULE, PneumaticsModuleType.REVPH, Launch.FWD, Launch.FWD);

  private double rightAppliedVolts = 0.0;
  private double leftAppliedVolts = 0.0;

  @Override
  public void updateInputs(ClawIOInputs inputs) {
    rightSim.update(0.02);
    leftSim.update(0.02);

    inputs.hasAlgae = AlgaeVisualizer.hasAlgae();
    inputs.clawIR = !AlgaeVisualizer.hasAlgae();

    inputs.clampPistonValue = clampPiston.get();
    inputs.launchPistonValue = launchPiston.get();

    inputs.rightPositionRad = rightSim.getAngularPositionRad();
    inputs.rightVelocityRadPerSec = rightSim.getAngularVelocityRadPerSec();
    inputs.rightAppliedVolts = rightAppliedVolts;
    inputs.rightCurrentAmps = new double[] {rightSim.getCurrentDrawAmps()};

    inputs.leftPositionRad = leftSim.getAngularPositionRad();
    inputs.leftVelocityRadPerSec = leftSim.getAngularVelocityRadPerSec();
    inputs.leftAppliedVolts = leftAppliedVolts;
    inputs.leftCurrentAmps = new double[] {leftSim.getCurrentDrawAmps()};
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
  public void resetClampPiston() {
    clampPiston.set(Value.kReverse);
  }

  @Override
  public void shootClampPiston() {
    clampPiston.set(Value.kForward);
  }

  @Override
  public void clampPistonDefault() {
    clampPiston.set(Value.kOff);
  }

  @Override
  public void resetLaunchPiston() {
    launchPiston.set(Value.kReverse);
  }

  @Override
  public void shootLaunchPiston() {
    launchPiston.set(Value.kForward);
  }

  @Override
  public void launchPistonDefault() {
    launchPiston.set(Value.kOff);
  }
  // FlywheelSim clawSim =
  //     new FlywheelSim(
  //         LinearSystemId.createFlywheelSystem(
  //             DCMotor.getFalcon500(2), Claw.clawMOI, Claw.clawGearing),
  //         DCMotor.getFalcon500(2),
  //         0);

  // @Override
  // public InputState getState() {
  //   clawSim.update(0.02);
  //   boolean currentlyIntaking = false;
  //   boolean currentlyExtaking = false;
  //   if (clawSim.getAngularVelocityRadPerSec() > 0) {
  //     currentlyIntaking = true;
  //   }
  //   if (clawSim.getAngularVelocityRadPerSec() < 0) {
  //     currentlyExtaking = false;
  //   }
  //   return new ClawStates.InputState(
  //       Units.radiansToDegrees(Units.radiansToDegrees(clawSim.getAngularVelocityRPM())),
  //       currentlyIntaking,
  //       currentlyExtaking);
  // }

  // @Override
  // public void setState(OutputState output) {
  //   output
  //       .voltage()
  //       .ifPresent(
  //           (volts) -> {
  //             clawSim.setInputVoltage(volts);
  //           });
  // }
}

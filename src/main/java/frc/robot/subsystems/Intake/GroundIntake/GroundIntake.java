package frc.robot.subsystems.Intake.GroundIntake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.GroundIntakeConstants;
import frc.robot.Robot;
import org.littletonrobotics.junction.Logger;

public class GroundIntake extends SubsystemBase {
  private final GroundIntakeIO groundIntakeIO;
  private final GroundIntakeIOInputsAutoLogged groundIntakeInputs =
      new GroundIntakeIOInputsAutoLogged();

  PIDController groundIntakePID =
      new PIDController(GroundIntakeConstants.Sim.kP, 0, GroundIntakeConstants.Sim.kD);
  ArmFeedforward groundIntakeFF =
      new ArmFeedforward(0, GroundIntakeConstants.Sim.kG, GroundIntakeConstants.Sim.kV);

  double groundIntakeSetpointRads = 0;

  public GroundIntake(GroundIntakeIO groundIntakeIO) {
    this.groundIntakeIO = groundIntakeIO;
  }

  @Override
  public void periodic() {
    groundIntakeIO.updateInputs(groundIntakeInputs);
    Logger.processInputs("Ground Intake Inputs", groundIntakeInputs);
    if (this.getCurrentCommand() != null)
      Logger.recordOutput(
          "CurrentCommands/GroundIntakeCommand", this.getCurrentCommand().getName());
  }

  public void clampedPID(double angleRads) {
    MathUtil.clamp(angleRads, GroundIntakeConstants.MIN_ANGLE, GroundIntakeConstants.MAX_ANGLE);
    this.groundIntakeSetpointRads = angleRads;
    if (Robot.isReal()) {
      // real pid
    } else {
      groundIntakeSetPID(groundIntakeSetpointRads);
    }
  }

  private void groundIntakeSetPID(double angleRads) {
    groundIntakeIO.setVoltage(
        groundIntakePID.calculate(groundIntakeInputs.groundIntakeRad, angleRads)
            + groundIntakeFF.calculate(angleRads, 0));
    Logger.recordOutput("Ground Intake/Ground Intake Setpoint", angleRads);
  }

  public Command setGroundIntakeState(double angleRads) {
    return this.run(() -> clampedPID(angleRads));
  }

  public Command setVoltage() {
    return this.run(
        () ->
            groundIntakeIO.setVoltage(
                groundIntakeFF.calculate(groundIntakeInputs.groundIntakeRad, 0)));
  }
}

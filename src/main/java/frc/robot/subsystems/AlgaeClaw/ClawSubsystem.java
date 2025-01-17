package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Claw;
import frc.robot.Robot;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class ClawSubsystem extends SubsystemBase {
  private final ClawIO clawIO;

  private PIDController clawPID;
  private SimpleMotorFeedforward clawff;

  private ClawStates.InputState clawCurrentState;

  private ClawStates.GoalState goal = new ClawStates.GoalState(0, false, false);

  public ClawSubsystem(ClawIO clawIO) {
    this.clawIO = clawIO;

    if (Robot.isReal()) {
      clawPID = new PIDController(Claw.Real.kP, Claw.Real.ki, Claw.Real.kD);
      clawff = new SimpleMotorFeedforward(Claw.Real.kF, Claw.Real.kV, Claw.Real.kA);
    }
    if (Robot.isSimulation()) {
      clawPID = new PIDController(Claw.Sim.kP, Claw.Sim.ki, Claw.Sim.kD);
      clawff = new SimpleMotorFeedforward(Claw.Sim.kF, Claw.Sim.kV, Claw.Sim.kA);
    }
  }

  public double calculateVoltage(double targetRPM) {
    double feedforward = clawff.calculate(targetRPM);
    double controlVoltage =
        feedforward + clawPID.calculate(clawCurrentState.currentRPM(), targetRPM);

    Logger.recordOutput("ClawPID", controlVoltage - feedforward);
    Logger.recordOutput("ClawFF", feedforward);

    return controlVoltage;
  }

  @Override
  public void periodic() {
    if (DriverStation.isEnabled()) {
      clawCurrentState = this.clawIO.getState();

      double volatge = calculateVoltage(goal.targetRPM());

      Logger.recordOutput("Goal", goal);
      Logger.recordOutput("Volatge", volatge);

      this.clawIO.setState(new ClawStates.OutputState(Optional.of(volatge)));
    }
  }

  public ClawStates.InputState getClawState() {
    return this.clawCurrentState;
  }

  public Command setClawVelocity(double targetRPM, boolean intaking, boolean extaking) {
    return new InstantCommand(
        () -> this.goal = new ClawStates.GoalState(targetRPM, intaking, extaking));
  }
}

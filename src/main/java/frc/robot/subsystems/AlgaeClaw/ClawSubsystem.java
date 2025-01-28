package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class ClawSubsystem extends SubsystemBase {
  private static final double launchSpeedRight = 1.0;
  private static final double launchSpeedLeft = 1.0;
  private static final double intakeSpeedRight = -1.0;
  private static final double intakeSpeedLeft = -0.2;
  // private static final double launchDelay = 1.0;

  private final ClawIO io;
  private final ClawIOInputsAutoLogged inputs = new ClawIOInputsAutoLogged();

  public ClawSubsystem(ClawIO io) {
    this.io = io;
    setDefaultCommand(
        run(
            () -> {
              io.setRightVoltage(0);
              io.setLeftVoltage(0);
            }));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("AlgaeClaw", inputs);
  }

  public Command runIntakeCommand() {
    return Commands.sequence(
            runOnce(
                () -> {
                  io.setRightVoltage(intakeSpeedRight);
                }),
            runOnce(
                () -> {
                  io.setLeftVoltage(intakeSpeedLeft);
                }),
            AlgaeVisualizer.takeAlgae(),
            runOnce(
                () -> {
                  io.shootClampPiston();
                })
            // Commands.idle()
            )
        .finallyDo(
            () -> {
              io.setRightVoltage(0.0);
              io.setLeftVoltage(0.0);
            });
  }

  public Command stopIntakeCommand() {
    return Commands.sequence(
        runOnce(
            () -> {
              io.setRightVoltage(0);
            }),
        runOnce(
            () -> {
              io.setLeftVoltage(0);
            }));
  }

  /** Returns a command that intakes a algae. */
  public Command intakeCommand() {
    return new ConditionalCommand(
        stopIntakeCommand(), runIntakeCommand(), () -> AlgaeVisualizer.hasAlgae());
  }

  public Command runLauncherCommand(double gravity) {
    return Commands.sequence(
            runOnce(
                () -> {
                  io.setRightVoltage(launchSpeedRight);
                }),
            runOnce(
                () -> {
                  io.setLeftVoltage(launchSpeedLeft);
                }),
            runOnce(
                () -> {
                  io.resetClampPiston();
                }),
            runOnce(
                () -> {
                  io.shootLaunchPiston();
                }),
            AlgaeVisualizer.shoot(gravity)
            // Commands.idle()
            )
        .finallyDo(
            () -> {
              io.resetLaunchPiston();
              io.setRightVoltage(0.0);
              io.setLeftVoltage(0.0);
            });
  }

  public Command stopLauncherCommand() {
    return Commands.sequence(
        runOnce(
            () -> {
              io.setRightVoltage(0);
            }),
        runOnce(
            () -> {
              io.setLeftVoltage(0);
            }));
  }

  /** Returns a command that launches a note. */
  public Command launchCommand(double gravity) {
    return new ConditionalCommand(
        runLauncherCommand(gravity), stopLauncherCommand(), () -> AlgaeVisualizer.hasAlgae());
  }

  public Command runLinearLauncherCommand() {
    return AlgaeVisualizer.linearShoot();
  }

  /** Returns a command that launches a note. */
  public Command linearLaunchCommand() {
    return new ConditionalCommand(
        runLinearLauncherCommand(), stopLauncherCommand(), () -> AlgaeVisualizer.hasAlgae());
  }

  // private final ClawIO clawIO;

  // private PIDController clawPID;
  // private SimpleMotorFeedforward clawff;

  // private ClawStates.InputState clawCurrentState;

  // private ClawStates.GoalState goal = new ClawStates.GoalState(0, false, false);

  // public ClawSubsystem(ClawIO clawIO) {
  //   this.clawIO = clawIO;

  //   if (Robot.isReal()) {
  //     clawPID = new PIDController(Claw.Real.kP, Claw.Real.ki, Claw.Real.kD);
  //     clawff = new SimpleMotorFeedforward(Claw.Real.kF, Claw.Real.kV, Claw.Real.kA);
  //   }
  //   if (Robot.isSimulation()) {
  //     clawPID = new PIDController(Claw.Sim.kP, Claw.Sim.ki, Claw.Sim.kD);
  //     clawff = new SimpleMotorFeedforward(Claw.Sim.kF, Claw.Sim.kV, Claw.Sim.kA);
  //   }
  // }

  // public double calculateVoltage(double targetRPM) {
  //   double feedforward = clawff.calculate(targetRPM);
  //   double controlVoltage =
  //       feedforward + clawPID.calculate(clawCurrentState.currentRPM(), targetRPM);

  //   Logger.recordOutput("ClawPID", controlVoltage - feedforward);
  //   Logger.recordOutput("ClawFF", feedforward);

  //   return controlVoltage;
  // }

  // @Override
  // public void periodic() {
  //   if (DriverStation.isEnabled()) {
  //     clawCurrentState = this.clawIO.getState();

  //     double volatge = calculateVoltage(goal.targetRPM());

  //     Logger.recordOutput("Goal", goal);
  //     Logger.recordOutput("Volatge", volatge);

  //     this.clawIO.setState(new ClawStates.OutputState(Optional.of(volatge)));
  //   }
  // }

  // public ClawStates.InputState getClawState() {
  //   return this.clawCurrentState;
  // }

  // public Command setClawVelocity(double targetRPM, boolean intaking, boolean extaking) {
  //   return new InstantCommand(
  //       () -> this.goal = new ClawStates.GoalState(targetRPM, intaking, extaking));
  // }
}

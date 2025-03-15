package frc.robot.commands.GroundIntake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;

// SteppableCommand (List of commands to run that run in order) but they are still bound in steps.

public class GroundIntakeDeploy extends Command {

  private GroundIntake groundIntake;

  double totalRampTimeSeconds = 0.0;
  double minVoltage = 0.0;
  double maxVoltage = 0.0;

  private final Timer timer;

  /* Positive votlage deploys downwards(inverts inside command) */
  public GroundIntakeDeploy(
      GroundIntake groundIntake,
      double minVoltage,
      double maxVoltage,
      double totalRampTimeSeconds) {
    this.minVoltage = minVoltage;
    this.maxVoltage = maxVoltage;
    this.groundIntake = groundIntake;
    this.totalRampTimeSeconds = totalRampTimeSeconds;
    this.timer = new Timer();
    timer.start();
    addRequirements(groundIntake);
  }

  @Override
  public void initialize() {
    timer.reset();
  }

  @Override
  public void execute() {
    double interpolateRatio = MathUtil.clamp(timer.get() / totalRampTimeSeconds, 0, 1);
    groundIntake.setVoltage(-MathUtil.interpolate(minVoltage, maxVoltage, interpolateRatio));
    // System.out.println(MathUtil.interpolate(minVoltage, maxVoltage, interpolateRatio));
    // System.out.println(timer.get());
  }

  @Override
  public void end(boolean interrupted) {
    groundIntake.setVoltage(0);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}

package frc.robot.commands.SuperStructure;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Arm.Arm;
import frc.robot.subsystems.Elevator.Elevator;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import org.littletonrobotics.junction.Logger;

public class FollowCommand extends Command {
  private final Arm arm;
  private final Elevator elevator;
  private final TreeMap<Double, double[]> path;
  private final Timer timer = new Timer();
  private double[] currentSetpoint = new double[3];

  public FollowCommand(Arm arm, Elevator elevator, TreeMap<Double, double[]> path) {
    this.elevator = elevator;
    this.arm = arm;
    this.path = path;
    addRequirements(elevator, arm);
    Set<Double> keySet = path.keySet();
    Double[] keys = keySet.toArray(new Double[0]);

    double[] keysArray = new double[keySet.size()];

    for (int i = 0; i < keySet.size(); i++) {
      keysArray[i] = keys[i];
    }
    Logger.recordOutput("Keys", keysArray);
  }

  @Override
  public void initialize() {
    timer.start();
    timer.reset();
    currentSetpoint = path.firstEntry().getValue();
  }

  @Override
  public void execute() {
    Double time = Math.round(timer.get() * 100) / 100.0;
    if (path.containsKey(time)) {
      currentSetpoint = path.get(time);
    }
    arm.armAndStrafeClampedPID(currentSetpoint[2], currentSetpoint[0]);
    elevator.clampedPID(currentSetpoint[1]);
  }

  @Override
  public void end(boolean interrupted) {}

  @Override
  public boolean isFinished() {
    Map.Entry<Double, double[]> lastEntry = path.lastEntry();
    return arm.atPosition(lastEntry.getValue()[2], lastEntry.getValue()[0])
        & elevator.atPosition(lastEntry.getValue()[1]);
  }
}

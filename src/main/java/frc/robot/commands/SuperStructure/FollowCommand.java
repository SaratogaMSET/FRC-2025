package frc.robot.commands.SuperStructure;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.Arm.Arm;
import frc.robot.subsystems.Elevator.Elevator;
import java.util.ArrayList;
import java.util.Map;
import java.util.TreeMap;
import org.littletonrobotics.junction.Logger;

public class FollowCommand extends Command {
  private final Arm arm;
  private final Elevator elevator;
  private final TreeMap<Double, double[]> path;
  private final Timer timer = new Timer();
  private double[] currentSetpoint = new double[3];
  private ArrayList<Translation2d> endEffector;
  private ArrayList<Translation2d> endEffectorSetpoints;

  public FollowCommand(Arm arm, Elevator elevator, TreeMap<Double, double[]> path) {
    this.elevator = elevator;
    this.arm = arm;
    this.path = path;
    endEffector = new ArrayList<Translation2d>();
    endEffectorSetpoints = new ArrayList<Translation2d>();

    addRequirements(elevator, arm);
  }

  @Override
  public void initialize() {
    timer.start();
    timer.reset();
    endEffector = new ArrayList<Translation2d>();
    endEffectorSetpoints = new ArrayList<Translation2d>();
    currentSetpoint = path.firstEntry().getValue();
  }

  @Override
  public void execute() {
    Double time = Math.round(timer.get() * 100) / 100.0;
    if (path.containsKey(time)) {
      currentSetpoint = path.get(time);
      endEffector.add(
          new Translation2d(
              RobotState.coralEndEffectorPose().getY(), RobotState.coralEndEffectorPose().getZ()));
      endEffectorSetpoints.add(
          new Translation2d(
              RobotState.coralForwardKinematics(
                      currentSetpoint[0], currentSetpoint[1], currentSetpoint[2])
                  .getY(),
              RobotState.coralForwardKinematics(
                      currentSetpoint[0], currentSetpoint[1], currentSetpoint[2])
                  .getZ()));
    }
    arm.armAndStrafeClampedPID(currentSetpoint[2], currentSetpoint[0]);
    elevator.clampedPID(currentSetpoint[1]);
    Logger.recordOutput("Follow Command/EndEffector", endEffector.toArray(Translation2d[]::new));
    Logger.recordOutput(
        "Follow Command/EndEffectorSetpoints", endEffectorSetpoints.toArray(Translation2d[]::new));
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

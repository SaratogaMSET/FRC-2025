package frc.robot.commands.SuperStructure;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.Coral.Arm.Arm;
import frc.robot.subsystems.Coral.Strafe.Strafe;
import frc.robot.subsystems.Elevator.Elevator;
import java.util.ArrayList;
import java.util.Map;
import java.util.Optional;
import java.util.TreeMap;
import org.littletonrobotics.junction.Logger;

public class FollowCommand extends Command {
  private final Arm arm;
  private final Strafe strafe;
  private final Elevator elevator;
  private final TreeMap<Double, Optional<double[]>> path;
  private final Timer timer = new Timer();
  private double[] currentSetpoint = new double[3];
  private ArrayList<Translation2d> endEffector;
  private ArrayList<Translation2d> endEffectorSetpoints;

  public FollowCommand(
      Arm arm, Strafe strafe, Elevator elevator, TreeMap<Double, Optional<double[]>> path) {
    this.elevator = elevator;
    this.strafe = strafe;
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
    for (Map.Entry<Double, Optional<double[]>> entry : path.entrySet()) {
      if (entry.getValue().isEmpty()) {
        cancel();
        return;
      }
    }
    currentSetpoint = path.firstEntry().getValue().get();
  }

  @Override
  public void execute() {
    Double time = Math.round(timer.get() * 100) / 100.0;
    if (path.containsKey(time) && path.get(time).isPresent()) {
      currentSetpoint = path.get(time).get();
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
    arm.clampedPID(currentSetpoint[2]);
    strafe.clampedPID(currentSetpoint[0]);
    elevator.clampedPID(currentSetpoint[1]);
    Logger.recordOutput("Follow Command/EndEffector", endEffector.toArray(Translation2d[]::new));
    Logger.recordOutput(
        "Follow Command/EndEffectorSetpoints", endEffectorSetpoints.toArray(Translation2d[]::new));
  }

  @Override
  public void end(boolean interrupted) {}

  @Override
  public boolean isFinished() {
    if (path.lastEntry().getValue().isEmpty()) {
      return true;
    }
    Map.Entry<Double, Optional<double[]>> lastEntry = path.lastEntry();
    return arm.atPosition(lastEntry.getValue().get()[2])
        & strafe.atPosition(lastEntry.getValue().get()[0])
        & elevator.atPosition(lastEntry.getValue().get()[1]);
  }
}

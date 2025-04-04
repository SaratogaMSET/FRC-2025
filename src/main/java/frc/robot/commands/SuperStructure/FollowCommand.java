package frc.robot.commands.SuperStructure;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.Coral.Arm.Arm;
import frc.robot.subsystems.Elevator.Elevator;
import java.util.ArrayList;
import java.util.Map;
import java.util.Optional;
import java.util.TreeMap;
import org.littletonrobotics.junction.Logger;

public class FollowCommand extends Command {
  private final Arm arm;
  private final Elevator elevator;
  private final TreeMap<Double, Optional<double[]>> path;
  private final Timer timer = new Timer();
  private double[] currentSetpoint = new double[3];
  private ArrayList<Translation2d> endEffector;
  private ArrayList<Translation2d> endEffectorSetpoints;
  private boolean slow;

  public FollowCommand(
      Arm arm, Elevator elevator, TreeMap<Double, Optional<double[]>> path, boolean slow) {
    this.elevator = elevator;
    this.arm = arm;
    this.path = path;
    this.slow = slow;
    endEffector = new ArrayList<Translation2d>();
    endEffectorSetpoints = new ArrayList<Translation2d>();

    addRequirements(elevator, arm);
  }

  public FollowCommand(Arm arm, Elevator elevator, TreeMap<Double, Optional<double[]>> path) {
    this(arm, elevator, path, false);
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
    Double time = Math.round(timer.get() / 0.02) * 0.02;
    Logger.recordOutput(
        "Follow Command/Condition to Add Setpoint",
        path.containsKey(time) && path.get(time).isPresent());
    Logger.recordOutput(
        "Follow Command/TimePoints", path.keySet().stream().mapToDouble(x -> x).toArray());
    Logger.recordOutput("Follow Command/currentTime", time);
    if (path.containsKey(time) && path.get(time).isPresent()) {
      currentSetpoint = path.get(time).get();
      endEffector.add(
          new Translation2d(
              RobotState.coralEndEffectorPose().getY(), RobotState.coralEndEffectorPose().getZ()));
      endEffectorSetpoints.add(
          new Translation2d(
              RobotState.coralForwardKinematics(currentSetpoint[0], currentSetpoint[1]).getY(),
              RobotState.coralForwardKinematics(currentSetpoint[0], currentSetpoint[1]).getZ()));
    }
    arm.clampedPID(currentSetpoint[1], slow);
    elevator.clampedPID(currentSetpoint[0]);

    Logger.recordOutput("Follow Command/CurrentElevatorSetpoint", currentSetpoint[0]);
    Logger.recordOutput("Follow Command/CurrentArmSetpoint", currentSetpoint[1]);
    Logger.recordOutput("Follow Command/EndEffector", endEffector.toArray(Translation2d[]::new));
    Logger.recordOutput(
        "Follow Command/EndEffectorSetpoints", endEffectorSetpoints.toArray(Translation2d[]::new));
  }

  @Override
  public void end(boolean interrupted) {}
}

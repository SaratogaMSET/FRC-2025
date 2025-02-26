package frc.robot.commands.SuperStructure;

import java.util.ArrayList;
import java.util.Map;
import java.util.TreeMap;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Arm.Arm;
import frc.robot.subsystems.Elevator.Elevator;

public class FollowCommand extends Command {
    private final Arm arm;
    private final Elevator elevator;
    private final TreeMap<Double, double[]> path;
    private final Timer timer = new Timer();
    
    public FollowCommand(Arm arm, Elevator elevator, TreeMap<Double, double[]> path) {
        this.elevator = elevator;
        this.arm = arm;
        this.path = path;
        addRequirements(elevator, arm);
    }

    @Override
    public void initialize() {
        timer.start();
    }

    @Override
    public void execute() {
        double time = timer.get();
        double[] setpoints = path.get(time);
        if (setpoints != null) {
            arm.setArmStateNaive(setpoints[2], setpoints[0]);
            elevator.clampedPID(setpoints[1]);
        }
    }

    @Override
    public boolean isFinished() {
        Map.Entry<Double, double[]> lastEntry = path.lastEntry();
        return arm.atPosition(lastEntry.getValue()[2], lastEntry.getValue()[0]) && elevator.atPosition(lastEntry.getValue()[1]);
    }
}

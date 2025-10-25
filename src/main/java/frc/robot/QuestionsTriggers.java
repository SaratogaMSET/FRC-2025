package frc.robot;

import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.SuperStructure.HoldArm;
import frc.robot.subsystems.Coral.Arm.Arm;
import frc.robot.subsystems.Elevator.Elevator;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.Roller.Roller;

public class QuestionsTriggers {

    // Q1
    // Returns a trigger that is always true
    public Trigger alwaysTrue() {
        
        return new Trigger(()  -> true);
    }
    // Q2
    // Returns a trigger that is true when an integer supplier is equal to a given integer
    public Trigger intEqualTo(IntSupplier supplier, int x) {
        
        return new Trigger(() -> supplier.getAsInt() == x);
     }
       
    // Q3
    // Returns a trigger that is true when the ground intake angle is greater than 1 radian
    // Look at RobotState.java
    public Trigger groundIntakeGreaterThanOne() {
        return new Trigger(() -> RobotState.getInstance().getGroundIntakeRads() > 1.0);
    }

    // Q4
    // Returns a trigger that is true when the elevator is at its top limit
    public Trigger elevatorAtTopLimit() {
        return new Trigger(() -> Constants.ElevatorConstants.HARD_LIMIT_HEIGHT == RobotState.getInstance().getElevatorHeightMeters());

    }

    // Q5
    // Returns a trigger that is true when the robot state is "SuperStructureState.IDLE"
    public Trigger robotStateIdle() {
        return new Trigger(() -> RobotState.getInstance().getSuperStructureState() == SuperStructure.SuperStructureState.IDLE);
    }

    // Q7
    // Returns a command that moves groundIntake to "intaking" position and runs the intake motor at 5V continously
    public Command moveIntakeAndRunIntake(GroundIntake groundIntake, Roller intake) {
        return groundIntake.setStateUntilAtPosition(GroundIntake.INTAKING).alongWith(intake.run(() -> intake.setIntakeVoltage(5)));
    }

    // Q8
    // Binds the "moveIntakeAndRunIntake" command to the A button on the driver controller
    // Think about whether to use "onTrue" or "whileTrue"
    public void bindCommandToAButton(CommandXboxController driver, GroundIntake groundIntake, Roller intake) {
        driver.a().whileTrue(moveIntakeAndRunIntake(groundIntake, intake));

    }

    // Q9
    // Go to the Elevator.java file and fill in the body of the method "setStateUntilPosition"
    

    // Q10
    // Binds a command that runs the elevator to half of its maximmum height when the right bumper on the
    // gunner controller is pressed and moves back to the bottom when the button is released
    public void bindElevatorToRightBumper(Elevator elevator, CommandXboxController gunner) {
        gunner.rightBumper().whileTrue(elevator.stateUntilPosition(() -> (Constants.ElevatorConstants.HARD_LIMIT_HEIGHT/2)))
        .onFalse(elevator.stateUntilPosition(() -> 0.0));
    }

    // Q11
    // Binds a command that prints "Hello World" to the console when the X button on the gunner controller is pressed
    public void bindPrintToXButton(CommandXboxController gunner) {
        gunner.x().onTrue(Commands.runOnce(() -> System.out.println("Hello World")));
    }

    // Q12
    // Creates a new command that runs commands A, B, and C all in parallel, but ending once both A and B are finished
    public Command doubleDeadlineCommand(Command a, Command b, Command c) {
        return(a.alongWith(b)).deadlineFor(c); 
    }

    // Q13
    // Creates a new command that starts command A, and only after X seconds have passed starts command B
    public Command staggeredCommand(Command a, Command b, DoubleSupplier seconds) {
        return (a).alongWith(new WaitCommand(seconds.getAsDouble()).andThen(b));
    
    }

    // Q14
    // Creates a new command that moves elevator to NO_COLLISION_MICKEY if it is below that height
    // while holding arm in place, and once elevator is at the setpoint, moves arm to the specified angle, 
    // then moves elevator to the specified height
    // Essentially
    // Move elevator to above NO_COLLISION_MICKEY if needed -> move arm -> move elevator
/**
    If elevator's elevator height is less than collision zone, then move elevator to no collision mickey and hold arm in place.
    if elevator's elevator height is greater than collision zone, then don't need to move.
    move arm to specified angle and the elevator is held in place.
    then, move elevator to its specified height.
    
**/
  

    public Command safeMoveElevatorAndArm(Elevator elevator, Arm arm, DoubleSupplier armAngle, Supplier<Double> elevatorHeight) {
        return (elevator.stateUntilPosition(() -> Elevator.NO_COLLISION_MICKEY).alongWith(arm.holdPosition()))
            .unless(() -> elevator.abovePosition(Elevator.NO_COLLISION_MICKEY))
            .andThen(arm.naiveUntilPosition(armAngle).raceWith(elevator.holdPosition()))
            .andThen(elevator.setElevatorState(elevatorHeight).alongWith(arm.holdPosition()));
    }

    // Q15
    // Binds a command to a trigger such that:
    // Once the robot enters the "IDLE" state, the safeMoveElevatorAndArm command runs the arm and elevator to IDLE positions
    public void bindSafeMoveToIdle(Elevator elevator, Arm arm) {
        robotStateIdle().whileTrue(safeMoveElevatorAndArm(elevator, arm, () -> Arm.IDLE, () -> Elevator.IDLE));

    }


  
}

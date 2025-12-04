package frc.robot;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.SuperStructure.SuperStructureState;
import frc.robot.subsystems.Coral.Arm.Arm;
import frc.robot.subsystems.Elevator.Elevator;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.Roller.Roller;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;

public class QuestionsTriggers {

  // Q1
  // Returns a trigger that is always true
  public Trigger alwaysTrue() {
    return new Trigger(() -> true);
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
    return new Trigger(() -> RobotState.getInstance().getGroundIntakeRads() > 1);
  }

  // Q4
  // Returns a trigger that returns true when the elevator is at its top limit
  public Trigger elevatorAtTopLimit() {
    return new Trigger(
        () ->
            RobotState.getInstance().getElevatorHeightMeters()
                == Constants.ElevatorConstants.HARD_LIMIT_HEIGHT);
  }

  // Q5
  // Returns a trigger that is true when the robot state is "SuperStructureState.IDLE"
  public Trigger robotStateIdle() {
    return new Trigger(
        () -> RobotState.getInstance().getSuperStructureState() == SuperStructureState.IDLE);
  }

  // Q7
  // Returns a command that moves groundIntake to "intaking" position and runs the intake mootor at
  // 5V continously
  public Command moveIntakeAndRunIntake(GroundIntake groundIntake, Roller intake) {
    return groundIntake
        .setGroundIntakeState(GroundIntake.INTAKING)
        .alongWith(intake.setVoltage(5, 0));
  }

  // Q8
  // Binds the "moveIntakeAndRunIntake" command to the A button on the driver controller
  // Think about whether to use "onTrue" or "whileTrue"
  public void bindCommandToAButton(
      CommandXboxController driver, GroundIntake groundIntake, Roller intake) {
    driver.a().onTrue(moveIntakeAndRunIntake(groundIntake, intake));
  }

  // Q9
  // Go to the Elevator.java file and fill in the body of the method "setStateUntilPosition"
  // done

  // Q10
  // Binds a command that runs the elevator to half of its maximmum height when the right bumper on
  // the
  // gunner controller is pressed and moves back to the bottom when the button is released
  public void bindElevatorToRightBumper(Elevator elevator, CommandXboxController gunner) {
    gunner
        .rightBumper()
        .whileTrue(
            elevator.stateUntilPosition(() -> Constants.ElevatorConstants.HARD_LIMIT_HEIGHT / 2))
        .onFalse(elevator.stateUntilPosition(() -> 0.0));
  }

  // *Q11
  // Binds a command that prints "Hello World" to the console when the X button on the gunner
  // controller is pressed
  public void bindPrintToXButton(CommandXboxController gunner) {
    gunner.x().onTrue(new InstantCommand(() -> System.out.println("Hello World")));
    ;
  }

  // Q12
  // Creates a new command that runs commands A, B, and C all in parallel, but ending once both A
  // and B are finished
  public Command doubleDeadlineCommand(Command a, Command b, Command c) {
    return Commands.deadline(a.alongWith(b), c);
  }

  // Q13
  // Creates a new command that starts command A, and only after X seconds have passed starts
  // command B
  public Command staggeredCommand(Command a, Command b, DoubleSupplier seconds) {
    return a.alongWith(new WaitCommand(seconds.getAsDouble()).andThen(b));
  }

  // Q14
  // Creates a new command that moves elevator to NO_COLLISION_MICKEY if it is below that height
  // while holding arm in place, and once elevator is at the setpoint, moves arm to the specified
  // angle,
  // then moves elevator to the specified height
  // Essentially
  // Move elevator to above NO_COLLISION_MICKEY if needed -> move arm -> move elevator
  public static Command safeMoveElevatorAndArm(
      Elevator elevator, Arm arm, DoubleSupplier armAngle, DoubleSupplier elevatorHeight) {
    return (elevator
            .setElevatorState(() -> Elevator.NO_COLLISION_MICKY)
            .alongWith(arm.holdPosition()))
        .until(
            () ->
                (RobotState.getInstance().getElevatorHeightMeters() > Elevator.NO_COLLISION_MICKY))
        .andThen((arm.naiveUntilPosition(armAngle)).raceWith(elevator.holdPosition()))
        .andThen(
            elevator
                .setElevatorState(() -> elevatorHeight.getAsDouble())
                .alongWith(arm.holdPosition()));
  }

  // Q15
  // Binds a command to a trigger such that:
  // Once the robot enters the "IDLE" state, the safeMoveElevatorAndArm command runs the arm and
  // elevator to IDLE positions
  public void bindSafeMoveToIdle(Elevator elevator, Arm arm) {
    robotStateIdle()
        .onTrue(safeMoveElevatorAndArm(elevator, arm, () -> Arm.IDLE, () -> Elevator.IDLE));
  }

  public static void logTriggerCommands(Elevator elevator, Arm arm) {
    SmartDashboard.putData(
        "QuestionTriggers/Q14",
        safeMoveElevatorAndArm(elevator, arm, () -> Units.degreesToRadians(67), () -> 1));
  }
}

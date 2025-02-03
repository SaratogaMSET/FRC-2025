package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.Autos.AutoPathHelper;
import frc.robot.subsystems.Arm.Arm;
import frc.robot.subsystems.Elevator.Elevator;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.Roller.Roller;
import java.util.HashMap;
import org.littletonrobotics.junction.Logger;

public class SuperStructure {

  public HashMap<SuperStructureState, Trigger> stateTriggers = new HashMap<>();

  public SuperStructureState currentState = SuperStructureState.IDLE;
  public SuperStructureState previousState = SuperStructureState.IDLE;
  public ScoringPosition currentScoringPosition = ScoringPosition.L2;

  private RobotContainer robot;

  public final Arm arm;
  public final GroundIntake groundIntake;
  public final Roller roller;
  public final Elevator elevator;

  Trigger intakeRequest;
  Trigger scoreCoralRequest;
  Trigger stepOverride; // TODO TEST ONLY

  Trigger setL2ScoringPosition;
  Trigger setL3ScoringPosition;
  Trigger setL4ScoringPosition;

  Trigger autoIntakeRequest =
      new Trigger(() -> AutoPathHelper.getIntakeRequest() && DriverStation.isAutonomousEnabled());
  Trigger autoScoreCoralRequest =
      new Trigger(
          () -> AutoPathHelper.getScoreCoralRequest() && DriverStation.isAutonomousEnabled());

  public enum SuperStructureState {
    IDLE,
    INTAKE_GROUND_CORAL,
    INTAKE_GROUND_CORAL_STOP,
    MICKEY_MOUSE_CORAL,
    INTAKE_CORAL_STOP,
    INTAKE_SPIN_BACKWARDS,
    INTAKE_CLAW_GRAB,
    ELEVATOR_ARM_VERTICAL,
    THREE_D_PRINTER_HORIZONTAL,
    SCORE_CORAL
  }

  public enum ScoringPosition {
    NONE,
    L2,
    L3,
    L4,
    ALGAE_PROCESSER,
    ALGAE_BARGE,
    CORAL
  }

  private void setState(SuperStructureState state) {
    previousState = currentState;
    currentState = state;
  }

  private void setScoringPosition(ScoringPosition position) {
    this.currentScoringPosition = position;
  }

  private Command setStateCommand(SuperStructureState state) {
    return new InstantCommand(() -> setState(state));
  }

  private Command setScoringPositionCommand(ScoringPosition position) {
    return new InstantCommand(() -> setScoringPosition(position));
  }

  public SuperStructureState getState() {
    return currentState;
  }

  public SuperStructure(RobotContainer robot) {
    /* Instantiate hashmap */
    this.robot = robot;
    this.arm = robot.arm;
    this.elevator = robot.elevator;
    this.groundIntake = robot.groundIntake;
    this.roller = robot.roller;

    for (SuperStructureState state : SuperStructureState.values()) {
      stateTriggers.put(state, new Trigger(() -> getState() == state));
    }

    configureRequests();
    configureSetScoringBindings();
    configureStateBindings();
  }

  public void configureRequests() {
    // TODO: TEMPORARY BUTTONS
    intakeRequest = robot.controller.rightTrigger().or(autoIntakeRequest);
    scoreCoralRequest = robot.controller.rightBumper().or(autoScoreCoralRequest);
    stepOverride = robot.controller.leftTrigger().debounce(1);

    setL2ScoringPosition = robot.controller.pov(1);
    setL3ScoringPosition = robot.controller.pov(2);
    setL4ScoringPosition = robot.controller.pov(3);
  }

  public void configureSetScoringBindings() {
    setL2ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L2));
    setL3ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L3));
    setL4ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L4));
  }

  public void configureStateBindings() {
    // IDLE
    stateTriggers
        .get(SuperStructureState.IDLE)
        .onTrue(elevator.setElevatorState(0))
        .onTrue(arm.setArmState(Arm.IDLE))
        .onTrue(groundIntake.setGroundIntakeState(GroundIntake.IDLE)) // Idle position

        // State Transition. TODO: add comment above the state transition
        .and(intakeRequest)
        .onTrue(setStateCommand(SuperStructureState.INTAKE_GROUND_CORAL));

    // INTAKE_GROUND_CORAL
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL)
        .onTrue(elevator.setElevatorState(0))
        .onTrue(arm.setArmState(Arm.IDLE))
        .onTrue(groundIntake.setGroundIntakeState(GroundIntake.INTAKING)) // Scoring position
        .whileTrue(roller.setVoltage(Roller.INTAKE_VOLTAGE))

        // State Transition
        .and(() -> roller.getGroundIntakeIR()) // TODO: These need to be exposed through robotState
        .onTrue(setStateCommand(SuperStructureState.INTAKE_GROUND_CORAL_STOP));

    // GROUND INTAKE NEGATE CONDITION
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL)
        .and(intakeRequest.negate())
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // INTAKE_GROUND_CORAL_STOP
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL_STOP)
        .onTrue(roller.setVoltage(0, Roller.INTAKE_VOLTAGE))
        // .whileTrue(lower_rollers.stop())
        .and(() -> false || stepOverride.getAsBoolean()) // TODO Remind Vibhu to implement
        .onTrue(setStateCommand(SuperStructureState.MICKEY_MOUSE_CORAL));

    // MICKEY_MOUSE_CORAL
    stateTriggers
        .get(SuperStructureState.MICKEY_MOUSE_CORAL) // TODO sim mickey mouse arm
        .onTrue(roller.setVoltage(0, Roller.MICKEY_MOUSE_VOLTAGE))
        .onTrue(groundIntake.setGroundIntakeState(GroundIntake.IDLE))
        // .whileTrue(rollers.dropVeloity())

        // .and(() -> rollers.mickey_mouse_reached()) TO BE IMPLEMENTED
        .and(() -> false || stepOverride.getAsBoolean())
        .onTrue(setStateCommand(SuperStructureState.INTAKE_CORAL_STOP));

    // INTAKE_CORAL_STOP
    stateTriggers
        .get(SuperStructureState.INTAKE_CORAL_STOP)
        .onTrue(roller.setVoltage(0))
        .and(() -> arm.atPosition(Arm.TRANSFER) && elevator.atPosition(Elevator.TRANSFER))
        .onTrue(setStateCommand(SuperStructureState.INTAKE_SPIN_BACKWARDS));

    // INTAKE_SPIN_BACKWARDS
    stateTriggers
        .get(SuperStructureState.INTAKE_SPIN_BACKWARDS)
        .onTrue(roller.setVoltage(0, Roller.HAND_OFF_CLAW)) // Moves Mickey Mouse Backwards + Extake
        // .and(() -> !roller.beamBreak && mickeyMouse.atPosition(PICKUP))
        .onTrue(setStateCommand(SuperStructureState.INTAKE_CLAW_GRAB));

    // INTAKE_CLAW_GRAB
    stateTriggers
        .get(SuperStructureState.INTAKE_CLAW_GRAB)
        // .whileTrue(arm.setClawTrue())
        // .and(() -> )
        .onTrue(setStateCommand(SuperStructureState.ELEVATOR_ARM_VERTICAL));

    // ELEVATOR_ARM_VERTICAL
    stateTriggers
        .get(SuperStructureState.ELEVATOR_ARM_VERTICAL)
        // .whileTrue() //move elevator and arm to scoring position
        // .and(() -> ) //at goal + score request
        .onTrue(setStateCommand(SuperStructureState.THREE_D_PRINTER_HORIZONTAL));

    // THREE_D_PRINTER_HORIZONTAL
    stateTriggers
        .get(SuperStructureState.THREE_D_PRINTER_HORIZONTAL)
        // .whileTrue() //3D Printer move
        // .and(() -> three_d_printer_horizontal.getIR())
        .onTrue(setStateCommand(SuperStructureState.SCORE_CORAL));

    // SCORE_CORAL
    stateTriggers
        .get(SuperStructureState.SCORE_CORAL)
        // .whileTrue() arm
        // .and(() -> )
        .onTrue(setStateCommand(SuperStructureState.IDLE));
  }

  public void periodic() {
    if (DriverStation.isAutonomousEnabled()) {
      switch (AutoPathHelper.getScoringLevel()) {
        case 2:
          currentScoringPosition = ScoringPosition.L2;
          break;
        case 3:
          currentScoringPosition = ScoringPosition.L3;
          break;
        case 4:
          currentScoringPosition = ScoringPosition.L4;
          break;
        default:
          break;
      }
    }
    Logger.recordOutput("SuperStructure/CurrentState", currentState);
    Logger.recordOutput("SuperStructure/PreviousState", previousState);
    Logger.recordOutput("SuperStructure/CurrentScoringPosition", currentScoringPosition);
  }
}

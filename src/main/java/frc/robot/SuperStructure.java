package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.Autos.AutoPathHelper;
import java.util.HashMap;
import org.littletonrobotics.junction.Logger;

public class SuperStructure {

  public HashMap<SuperStructureState, Trigger> stateTriggers = new HashMap<>();

  public SuperStructureState currentState = SuperStructureState.IDLE;
  public SuperStructureState previousState = SuperStructureState.IDLE;
  public ScoringPosition currentScoringPosition = ScoringPosition.L2;

  private RobotContainer robot;

  Trigger intakeRequest;
  Trigger scoreCoralRequest;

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
    for (SuperStructureState state : SuperStructureState.values()) {
      stateTriggers.put(state, new Trigger(() -> getState() == state));
    }
    configureRequests();
    configureSetScoringBindings();
    configureStateBindings();
  }

  public void configureRequests() {
    // TODO: TEMPORARY BUTTONS
    intakeRequest = robot.controller.povUp().or(autoIntakeRequest);
    scoreCoralRequest = robot.controller.povDown().or(autoScoreCoralRequest);

    setL2ScoringPosition = robot.controller.pov(1);
    setL3ScoringPosition = robot.controller.pov(2);
    setL4ScoringPosition = robot.controller.pov(3);
  }

  public void configureSetScoringBindings() {
    setL2ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L2));
    setL3ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L3));
    setL4ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L4));
  }
  // TODO: fix ur names they disgusting
  public void configureStateBindings() {
    // IDLE
    stateTriggers
        .get(SuperStructureState.IDLE)
        // .whileTrue() // everything goes into neutral position

        // State Transition. TODO: add comment above the state transition
        .and(intakeRequest)
        .onTrue(setStateCommand(SuperStructureState.INTAKE_GROUND_CORAL));

    // INTAKE_GROUND_CORAL
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL)
        // .whileTrue(ground_intake.down()) // onTrue (? most likely)
        // .whileTrue(rollers.run())
        // .and(() -> ground_intake.getIR()) // TODO: These need to be exposed through robotState

        // State Transition
        .onTrue(setStateCommand(SuperStructureState.INTAKE_GROUND_CORAL_STOP))
        .and(intakeRequest.negate())
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // INTAKE_GROUND_CORAL_STOP
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL_STOP)
        // .whileTrue(lower_rollers.stop())
        // .and(() -> ground_intake.currentSpike())
        .onTrue(setStateCommand(SuperStructureState.MICKEY_MOUSE_CORAL));

    // MICKEY_MOUSE_CORAL
    stateTriggers
        .get(SuperStructureState.MICKEY_MOUSE_CORAL)
        // .whileTrue(rollers.dropVeloity())

        // .and(() -> rollers.mickey_mouse_reached())
        .onTrue(setStateCommand(SuperStructureState.INTAKE_CORAL_STOP));

    // INTAKE_CORAL_STOP
    stateTriggers
        .get(SuperStructureState.INTAKE_CORAL_STOP)
        // .whileTrue(intake.stop())
        // .and(() -> arm.atPosition(TRANSFER) && elevator.atPostion(TRANSFER))
        .onTrue(setStateCommand(SuperStructureState.INTAKE_SPIN_BACKWARDS));

    // INTAKE_SPIN_BACKWARDS
    stateTriggers
        .get(SuperStructureState.INTAKE_SPIN_BACKWARDS)
        // .whileTrue(rollers.spin_backwards())
        // .and(() -> ) // elevator and arm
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

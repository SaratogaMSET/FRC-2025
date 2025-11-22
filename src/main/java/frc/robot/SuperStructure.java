package frc.robot;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
// import frc.robot.commands.Coral.CoralCommands;
// import frc.robot.commands.Coral.CoralCommands.CoralPositions;
// import frc.robot.subsystems.Coral.Arm.Arm;
// import frc.robot.subsystems.Coral.CoralVisualizer;
// import frc.robot.subsystems.Coral.Strafe.Strafe;
// import frc.robot.subsystems.Elevator.Elevator;
// import frc.robot.subsystems.Hang.Hang;
// import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
// import frc.robot.subsystems.Intake.Roller.Roller;
// import frc.robot.subsystems.LEDs.LEDs;
import frc.robot.subsystems.SuperstructureVisualizer;
import java.util.HashMap;
import org.littletonrobotics.junction.Logger;

public class SuperStructure {

  public HashMap<SuperStructureState, Trigger> stateTriggers = new HashMap<>();

  public SuperStructureState currentState = SuperStructureState.TEST_STATE;
  public SuperStructureState previousState = SuperStructureState.IDLE;
  public ScoringPosition currentScoringPosition = ScoringPosition.L4;
  public ScoringPosition prevLoopScoringPosition = ScoringPosition.L4;
  private ScoringPosition lockedScoringPosition = ScoringPosition.L4;
  // score runs the scoring position from the time when prep is called.

  private RobotContainer robot;

  // All coral / arm / strafe / elevator / intake / hang / LED subsystem references removed
  // from this file to avoid using those systems directly here.

  boolean stepOverride;

  public BranchSelection branch;

  private SuperstructureVisualizer setpointVisualizer =
      new SuperstructureVisualizer("SuperStructureSetpoint", new Color8Bit(Color.kHotPink));
  private SuperstructureVisualizer realVisualizer =
      new SuperstructureVisualizer("SuperStructureReal", null);

  private Timer stateTimer = new Timer();

  public enum SuperStructureState {
    IDLE,
    INTAKE_GROUND_CORAL,
    INTAKE_GROUND_CORAL_HALF,
    EXTAKE_GROUND_CORAL,
    INTAKE_CORAL_STOP,
    INTAKE_SPIN_BACKWARDS,
    INTAKE_CLAW_GRAB,

    PREP_SCORE_CORAL,
    INTERMEDIATE_SCORE_CORAL,
    SCORE_CORAL,
    BAIL_SCORE_CORAL,

    ALGAE_ICECREAM_INTAKE,
    ALGAE_REEF_INTAKE,
    ALGAE_GROUND_INTAKE,
    ALGAE_STORE,

    ALGAE_BARGE_PREP,
    ALGAE_PROCESSER_PREP,
    ALGAE_SCORE,

    HANG_TEST,
    HANG_FINAL,

    HOME_EVERYTHING,

    TEST_STATE
  }

  public enum ScoringPosition {
    NONE,
    L2,
    L3,
    L4,
    ALGAE_REMOVAL_HIGH,
    ALGAE_REMOVAL_LOW,
    ALGAE_PROCESSER,
    ALGAE_BARGE,
    CORAL
  }

  public enum BranchSelection {
    LEFT,
    RIGHT,

    // None Aligns to the Center of the reef face
    NONE
  }

  public SuperStructure(RobotContainer robot) {
    /* Instantiate hashmap */
    this.robot = robot;
    // All direct references to arm, elevator, ground intake, roller, LEDs, strafe, and hang
    // have been removed from this file.

    for (SuperStructureState state : SuperStructureState.values()) {
      stateTriggers.put(state, new Trigger(() -> getState() == state));
    }

    // Default branch selection
    branch = BranchSelection.LEFT;

    // These are now stubs – all coral/intake/elevator/hang/algae/LED logic has been removed.
    configureRequests();
    configureSetScoringBindings();
    configureBranchBindings();
    configureStateBindings();

    stateTimer.start();

    System.out.println("Finish Superstructure Triggers");
  }

  /**
   * All controller bindings related to: - coral intake/scoring - arm / strafe - elevator - ground
   * intake / roller - algae - hang - LEDs
   *
   * <p>have been removed from this method.
   */
  public void configureRequests() {
    // Intentionally left blank after removing coral / intake / hang / algae / LED code.
  }

  /**
   * All scoring position bindings that depended on coral / elevator / arm / strafe have been
   * removed.
   */
  public void configureSetScoringBindings() {
    // Intentionally left blank.
  }

  /** All branch bindings that depended on coral / algae scoring have been removed. */
  public void configureBranchBindings() {
    // Intentionally left blank.
  }

  /**
   * All state machine bindings that controlled: - coral intake and scoring - arm / strafe motions -
   * elevator movements - ground intake / roller actions - hang sequences - algae intake/score - LED
   * behavior
   *
   * <p>have been removed from this method.
   */
  public void configureStateBindings() {
    // Intentionally left blank.
  }

  public void periodic() {
    // Keep visualizers and general logging; remove coral/elevator/strafe/hardware actions.

    setpointVisualizer.update(
        RobotState.getInstance().getElevatorSetpointMeters(),
        RobotState.getInstance().getStrafeSetpointMeters(),
        RobotState.getInstance().getArmSetpointRadians());

    realVisualizer.update(
        RobotState.getInstance().getElevatorHeightMeters(),
        RobotState.getInstance().getStrafePosMeters(),
        RobotState.getInstance().getArmAngleRads());

    // Autonomous coral/algae scoring position updates removed.

    prevLoopScoringPosition = currentScoringPosition;

    // Coral pose / scoring-specific logging removed.
    // Logger.recordOutput(
    //     "SuperStructure/CoralPose",
    //     RobotState.getInstance()
    //         .getEstimatedPose()
    //         .transformBy(
    //             new Transform2d(
    //                 RobotState.robotRelativeToStrafeMeters(
    //                     RobotState.getInstance().getStrafePosMeters()),
    //                 0.0,
    //                 new Rotation2d(Math.PI / 2))));

    Logger.recordOutput("SuperStructure/BranchSelection", branch);
    Logger.recordOutput("SuperStructure/CurrentState", currentState);
    Logger.recordOutput("SuperStructure/PreviousState", previousState);
    Logger.recordOutput("SuperStructure/CurrentScoringPosition", currentScoringPosition);
    Logger.recordOutput("SuperStructure/LockedScoringPosition", lockedScoringPosition);
    Logger.recordOutput("SuperStructure/AtBranchPose", RobotState.getInstance().isAtBranchPose());
    Logger.recordOutput(
        "SuperStructure/ReadyToAutoScore", RobotState.getInstance().isReadyToAutoScore());

    // RobotState.getInstance().setSuperStructureState(currentState);
    // RobotState.getInstance().setLockedScoringPosition(lockedScoringPosition);
  }

  private void setState(SuperStructureState state) {
    stateTimer.reset();
    previousState = currentState;
    currentState = state;
    stepOverride = false;
  }

  private void setScoringPosition(ScoringPosition position) {
    this.currentScoringPosition = position;
  }

  public Command setStateCommand(SuperStructureState state) {
    return new InstantCommand(() -> setState(state));
  }

  private Command setScoringPositionCommand(ScoringPosition position) {
    return new InstantCommand(() -> setScoringPosition(position));
  }

  public SuperStructureState getState() {
    return currentState;
  }

  public Command setBranchPosition(BranchSelection branch) {
    return new InstantCommand(() -> this.branch = branch);
  }

  public Command updateBranchPositionWithAlgae() {
    // This helper no longer has any effect since all algae-related behavior has been removed.
    return Commands.either(
        setBranchPosition(BranchSelection.NONE),
        Commands.none(),
        () ->
            (currentScoringPosition == ScoringPosition.ALGAE_REMOVAL_LOW
                || currentScoringPosition == ScoringPosition.ALGAE_REMOVAL_HIGH));
  }
}

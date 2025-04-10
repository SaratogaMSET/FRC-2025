package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.Autos.AutoPathHelper;
import frc.robot.commands.Coral.CoralCommands;
import frc.robot.commands.Coral.CoralCommands.CoralPositions;
import frc.robot.subsystems.Coral.Arm.Arm;
import frc.robot.subsystems.Coral.CoralVisualizer;
import frc.robot.subsystems.Coral.Strafe.Strafe;
import frc.robot.subsystems.Elevator.Elevator;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.Roller.Roller;
import frc.robot.subsystems.LEDs.LEDs;
import frc.robot.subsystems.SuperstructureVisualizer;
import java.util.HashMap;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class SuperStructure {

  public HashMap<SuperStructureState, Trigger> stateTriggers = new HashMap<>();

  public SuperStructureState currentState = SuperStructureState.TEST_STATE;
  public SuperStructureState previousState = SuperStructureState.IDLE;
  public ScoringPosition currentScoringPosition = ScoringPosition.L4;
  public ScoringPosition prevLoopScoringPosition = ScoringPosition.L4;
  private ScoringPosition lockedScoringPosition =
      ScoringPosition.L4; // When Ishir gets trigger happy :P

  private RobotContainer robot;

  public final Strafe strafe;
  public final Arm arm;
  public final LEDs led;
  public final GroundIntake groundIntake;
  public final Roller roller;
  public final Elevator elevator;

  @AutoLogOutput(key = "SuperStructure/Requests/IntakeRequest")
  Trigger intakeRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/ExtakeRequest")
  Trigger extakeRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/PrepCoralScoreRequest")
  Trigger prepScoreCoralRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/CoralScoreRequest")
  Trigger scoreCoralRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/HalfGroundIntakeRequest")
  Trigger halfGroundIntakeRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/AlgaeReefPickupRequest")
  Trigger algaeReefRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/AlgaeGroundIntakePickupRequest")
  Trigger algaeGroundRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/AlgaeIceCreamPickupRequest")
  Trigger algaeIceCreamRequest;

  @AutoLogOutput(
      key = "SuperStructure/Requests/AlgaePrepProcessorRequest") // TODO: we need a prep probably
  Trigger processorRequest;

  @AutoLogOutput(
      key = "SuperStructure/Requests/AlgaePrepBargeRequest") // TODO: we need a prep probably
  Trigger bargeRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/AlgaeScoreRequest") // TODO: we need a prep probably
  Trigger algaeScoreRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/OverrideIdleRequest")
  Trigger overrideIdleRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/HomeRequest")
  Trigger homeRequest;

  boolean stepOverride;

  public BranchSelection branch;

  @AutoLogOutput(key = "SuperStructure/Requests/LeftBranchRequest")
  Trigger leftBranchRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/RightBranchRequest")
  Trigger rightBranchRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/AlgaeDescoreHighRequest")
  Trigger algaeDescoreHighRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/AlgaeDescoreLowRequest")
  Trigger algaeDescoreLowRequest;

  Trigger unJamRequest;

  Trigger setL2ScoringPosition;
  Trigger setL3ScoringPosition;
  Trigger setL4ScoringPosition;

  private SuperstructureVisualizer setpointVisualizer =
      new SuperstructureVisualizer("SuperStructureSetpoint", new Color8Bit(Color.kHotPink));
  private SuperstructureVisualizer realVisualizer =
      new SuperstructureVisualizer("SuperStructureReal", null);

  @AutoLogOutput(key = "SuperStructure/AutoRequests/AutoIntakeRequest")
  Trigger autoIntakeRequest =
      new Trigger(() -> AutoPathHelper.getIntakeRequest() && DriverStation.isAutonomousEnabled());

  @AutoLogOutput(key = "SuperStructure/AutoRequests/AutoPrepCoralRequest")
  Trigger autoPrepCoralRequest =
      new Trigger(
          () -> AutoPathHelper.getPrepCoralRequest() && DriverStation.isAutonomousEnabled());

  @AutoLogOutput(key = "SuperStructure/AutoRequests/AutoScoreCoralRequest")
  Trigger autoScoreCoralRequest =
      new Trigger(
          () -> AutoPathHelper.getScoreCoralRequest() && DriverStation.isAutonomousEnabled());

  @AutoLogOutput(key = "SuperStructure/AutoRequests/TeleopAutoAllScoreRequest")
  Trigger teleopAutoAllScoreRequest =
      new Trigger(() -> RobotState.getInstance().isReadyToAutoScore());

  Trigger finishDescoreRequest =
      new Trigger(
          () ->
              AutoPathHelper.getFinishAlgaeDescoreRequest() && DriverStation.isAutonomousEnabled());

  private Timer stateTimer = new Timer();

  public enum SuperStructureState {
    IDLE,
    INTAKE_GROUND_CORAL,
    INTAKE_GROUND_CORAL_HALF,
    INTAKE_UNJAM,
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
    this.arm = robot.arm;
    this.elevator = robot.elevator;
    this.groundIntake = robot.groundIntake;
    this.roller = robot.roller;
    this.led = robot.led;
    this.strafe = robot.strafe;

    for (SuperStructureState state : SuperStructureState.values()) {
      stateTriggers.put(state, new Trigger(() -> getState() == state));
    }

    configureRequests();
    configureSetScoringBindings();
    configureBranchBindings();
    configureStateBindings();

    stateTimer.start();

    System.out.println("Finish Superstructure Triggers");
  }

  public void configureRequests() {

    intakeRequest =
        robot.controller.rightTrigger().or(robot.gunner.rightBumper()).or(autoIntakeRequest);
    scoreCoralRequest =
        robot.controller.b().or(autoScoreCoralRequest).or(teleopAutoAllScoreRequest);

    prepScoreCoralRequest =
        robot
            .controller
            .leftBumper()
            .or(autoPrepCoralRequest)
            .or(() -> RobotState.getInstance().isReadyToPrep());

    extakeRequest = robot.controller.leftTrigger().or(robot.gunner.leftBumper());

    halfGroundIntakeRequest = robot.controller.rightBumper();

    unJamRequest = robot.gunner.leftTrigger();

    algaeReefRequest = robot.gunner.pov(2);
    algaeGroundRequest = robot.gunner.pov(3);
    algaeIceCreamRequest = robot.gunner.pov(4);

    bargeRequest = robot.gunner.povDown();
    processorRequest = robot.gunner.povUpLeft();

    leftBranchRequest = robot.gunner.povLeft();
    rightBranchRequest = robot.gunner.povRight();
    algaeDescoreHighRequest = robot.gunner.povUp();
    algaeDescoreLowRequest = robot.gunner.povDown();

    robot.gunner.leftTrigger().onTrue(new InstantCommand(() -> stepOverride = true));

    overrideIdleRequest = robot.controller.povDown().or(robot.gunner.rightTrigger());

    setL2ScoringPosition = robot.gunner.a();
    setL3ScoringPosition = robot.gunner.x();
    setL4ScoringPosition = robot.gunner.y();
    homeRequest = robot.gunner.b();

    branch = BranchSelection.LEFT;
  }

  public void configureSetScoringBindings() {
    setL2ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L2));
    setL3ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L3));
    setL4ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L4));
  }

  public void configureBranchBindings() {
    leftBranchRequest.onTrue(setBranchPosition(BranchSelection.LEFT));
    rightBranchRequest.onTrue(setBranchPosition(BranchSelection.RIGHT));
    algaeDescoreHighRequest
        .onTrue(setScoringPositionCommand(ScoringPosition.ALGAE_REMOVAL_HIGH))
        .onTrue(setBranchPosition(BranchSelection.NONE));
    algaeDescoreLowRequest
        .onTrue(setScoringPositionCommand(ScoringPosition.ALGAE_REMOVAL_LOW))
        .onTrue(setBranchPosition(BranchSelection.NONE));
  }

  public void configureStateBindings() {
    for (Trigger trigger : stateTriggers.values()) {
      trigger
          .and(overrideIdleRequest)
          .onTrue(new InstantCommand(() -> RobotState.getInstance().setReadyToAutoScore(false)))
          .onTrue(new InstantCommand(() -> RobotState.getInstance().setReadyToPrep(false)))
          .onTrue(setStateCommand(SuperStructureState.IDLE));
    }

    new Trigger(() -> DriverStation.isEnabled()).onTrue(setStateCommand(SuperStructureState.IDLE));

    stateTriggers
        .get(SuperStructureState.HOME_EVERYTHING)
        // It's unsafe to run the avoiding all collisions code without first homing!
        .onTrue(
            Commands.sequence(
                CoralCommands.setArmAndStrafeStateAvoidingCollision(
                        strafe, arm, () -> Arm.PREPL4, () -> Strafe.IDLE)
                    .alongWith(elevator.setElevatorState(() -> Elevator.IDLE))
                    .until(
                        () ->
                            CoralCommands.atPosition(strafe, arm, CoralPositions.HOME)
                                && elevator.atPosition(Elevator.IDLE)),
                Commands.parallel(
                        elevator.elevatorHomeCommand(), CoralCommands.homeStrafe(arm, strafe))
                    .andThen(
                        Commands.waitUntil(homeRequest.negate()),
                        this.setStateCommand(SuperStructureState.IDLE))))
        .and(() -> elevator.isHomed() && strafe.isHomed() && !homeRequest.getAsBoolean())
        .whileTrue(setStateCommand(previousState));

    // IDLE
    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(() -> DriverStation.isEnabled())
        .onTrue(roller.setIntakeMode(false))
        .onTrue(roller.setVoltage(0))
        .onTrue(
            Commands.either(
                CoralCommands.moveAllWithoutCollision(
                    elevator, strafe, arm, CoralPositions.IDLE, Elevator.IDLE, true),
                CoralCommands.moveAllWithoutCollision(
                    elevator, strafe, arm, CoralPositions.IDLE, Elevator.IDLE, false),
                () -> DriverStation.isAutonomousEnabled()))
        .onTrue(groundIntake.setGroundIntakeState(GroundIntake.STOW))

        // State Transition.
        .and(intakeRequest)
        .onTrue(setStateCommand(SuperStructureState.INTAKE_GROUND_CORAL));

    // Transition to Home
    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(() -> DriverStation.isEnabled())
        .and(() -> !elevator.isHomed() || !strafe.isHomed())
        .and(() -> Robot.isReal())
        .onTrue(setStateCommand(SuperStructureState.HOME_EVERYTHING));

    // Transition to Home with Home Request
    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(homeRequest)
        .onTrue(
            Commands.runOnce(
                () -> {
                  elevator.setHomed(false);
                  strafe.setHomed(false);
                }))
        .onTrue(this.setStateCommand(SuperStructureState.HOME_EVERYTHING));

    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(algaeGroundRequest)
        .onTrue(setStateCommand(SuperStructureState.ALGAE_GROUND_INTAKE));

    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(extakeRequest)
        .onTrue(setStateCommand(SuperStructureState.EXTAKE_GROUND_CORAL));

    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(algaeIceCreamRequest)
        .onTrue(setStateCommand(SuperStructureState.ALGAE_ICECREAM_INTAKE));

    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(algaeReefRequest)
        .onTrue(setStateCommand(SuperStructureState.ALGAE_REEF_INTAKE));

    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(prepScoreCoralRequest)
        .onTrue(setStateCommand(SuperStructureState.PREP_SCORE_CORAL));

    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(halfGroundIntakeRequest)
        .onTrue(setStateCommand(SuperStructureState.INTAKE_GROUND_CORAL_HALF));

    // INTAKE_GROUND_CORAL
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL)
        .onTrue(groundIntake.setGroundIntakeState(GroundIntake.INTAKING))
        .onTrue(
            CoralCommands.moveAllWithoutCollision(
                elevator, strafe, arm, CoralPositions.GROUND_INTAKE, Elevator.IDLE, false))
        .onTrue(roller.setVoltage(Roller.INTAKE_VOLTAGE, Roller.INTAKE_FEEDER_VOLTAGE))
        .whileTrue(Commands.run(() -> CoralVisualizer.takeAutoCoral()))

        // State Transition
        .and(() -> RobotState.getInstance().isMickeyLimitSwitch() || stepOverride)
        .debounce(0.06)
        .onTrue(roller.setVoltage(0, Roller.MICKEY_MOUSE_VOLTAGE))
        .onTrue(setStateCommand(SuperStructureState.INTAKE_CORAL_STOP));

    // GROUND INTAKE NEGATE CONDITION
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL)
        // State Transition
        .and(intakeRequest.negate())
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // UNJAM
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL)
        .and(unJamRequest)
        .onTrue(setStateCommand(SuperStructureState.INTAKE_UNJAM));

    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL_HALF)
        .and(unJamRequest)
        .onTrue(setStateCommand(SuperStructureState.INTAKE_UNJAM));

    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(unJamRequest)
        .onTrue(setStateCommand(SuperStructureState.INTAKE_UNJAM));

    stateTriggers.get(SuperStructureState.INTAKE_UNJAM).onTrue(robot.unJam());

    stateTriggers
        .get(SuperStructureState.INTAKE_UNJAM)
        .and(unJamRequest.negate())
        .onTrue(setStateCommand(SuperStructureState.IDLE));
    // EXTAKE_GROUND_CORAL
    stateTriggers
        .get(SuperStructureState.EXTAKE_GROUND_CORAL)
        .onTrue(roller.setVoltage(-Roller.INTAKE_VOLTAGE, -Roller.INTAKE_VOLTAGE))
        .onTrue(groundIntake.setGroundIntakeState(GroundIntake.HALF_POSITION))
        // State Transition
        .and(extakeRequest.negate())
        .onTrue(setStateCommand(previousState));

    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL_HALF)
        .onTrue(roller.setVoltage(Roller.INTAKE_VOLTAGE, Roller.INTAKE_FEEDER_VOLTAGE))
        .onTrue(groundIntake.setGroundIntakeState(GroundIntake.HALF_POSITION))

        // State Transition to Ground Intake(IS THIS PHYSICALLY POSSIBLE?)
        .and(intakeRequest)
        .onTrue(setStateCommand(SuperStructureState.INTAKE_GROUND_CORAL));

    // Transition Half Intake to IDLE.
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL_HALF)
        .and(halfGroundIntakeRequest.negate())
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // INTAKE_CORAL_STOP.
    // Moves Arm + Elevator to handoff position. Clasps the coral whilst it's inside MICKY
    // Uses static voltage output near end of the path to ensure a proper grasp on coral.
    stateTriggers
        .get(SuperStructureState.INTAKE_CORAL_STOP)
        .onTrue(roller.setVoltage(0, Roller.MICKEY_MOUSE_VOLTAGE))
        .onTrue(robot.rumbleCommandStartEnd().withTimeout(1))
        // .onTrue(groundIntake.setGroundIntakeState(GroundIntake.IDLE))
        .onTrue(elevator.setElevatorState(() -> Elevator.TRANSFER))
        .onTrue(
            CoralCommands.setArmAndStrafeStateAvoidingCollision(
                    strafe, arm, CoralPositions.TRANSFER)
                .until(() -> arm.atPosition(Arm.TRANSFER, 10))
                .andThen(arm.setVoltageState(-2)))

        // State Transition
        .and(
            () ->
                CoralCommands.atPosition(strafe, arm, CoralPositions.TRANSFER)
                        && elevator.atPosition(Elevator.TRANSFER)
                    || stepOverride
                    || stateTimer.hasElapsed(2))
        .onTrue(arm.setVoltageState(0))
        .onTrue(Commands.runOnce(arm::stopArm, arm))
        .onTrue(setStateCommand(SuperStructureState.INTAKE_SPIN_BACKWARDS));

    // INTAKE_SPIN_BACKWARDS
    // Elevator up and micky spins backwards to grasp the coral above where micky is.
    stateTriggers
        .get(SuperStructureState.INTAKE_SPIN_BACKWARDS)
        .onTrue(roller.setVoltage(0, Roller.HAND_OFF_CLAW)) // Moves Mickey Mouse Backwards + Extake
        .onTrue(elevator.setElevatorState(() -> Elevator.HAND_OFF_CLAW))
        .onTrue(arm.setStateNaive(() -> Arm.HAND_OFF_CLAW))
        // State Transition
        .and(
            () ->
                stepOverride
                    || stateTimer.hasElapsed(1)
                    || (arm.atPosition(Arm.HAND_OFF_CLAW)
                        && elevator.atPosition(Elevator.HAND_OFF_CLAW)))
        .onTrue(setStateCommand(SuperStructureState.INTAKE_CLAW_GRAB));

    // INTAKE_CLAW_GRAB
    // Naive reset back to IDLE, avoids collision avoidance for speed.
    stateTriggers
        .get(SuperStructureState.INTAKE_CLAW_GRAB)
        .onTrue(roller.setVoltage(0, Roller.INTAKE_CLAW_GRAB))
        .whileTrue(Commands.run(() -> CoralVisualizer.moveToArm()))
        .onTrue(
            // CoralCommands.elevAndArmUntilPosition(
            //         elevator,
            //         arm,
            //         () -> Elevator.INTAKE_CLAW_GRAB,
            //         () -> Arm.INTAKE_CLAW_GRAB,
            //         true)
            //     .withTimeout(2)
            //     .andThen(strafe.naiveUntilPosition(() -> Strafe.SLAM_CORAL))
            //     .andThen(elevator.stateUntilPosition(() -> Elevator.SLAM_CORAL))
            //     .andThen(arm.naiveUntilPosition(() -> Arm.SLAM_CORAL, true).withTimeout(0.5))

            arm.setStateNaive(() -> Arm.IDLE, true))

        // State Transition
        .and(
            () ->
                stepOverride
                    || (arm.abovePosition(Arm.ARM_COLLISION_MICKY))
                    || stateTimer.hasElapsed(2))
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // PREP_SCORE
    // Command strafeTrackBranch =
    //     strafe
    //         .alignToBranch(() -> branch)
    //         .alongWith(arm.setNaiveToPrep(() -> currentScoringPosition, true))
    //         .alongWith(elevator.setPrepElevatorState(() -> currentScoringPosition));

    // These two commands are needed in order for the state to loop into itself
    Command prepScore =
        Commands.parallel(
            updateBranchPositionWithAlgae()
                .andThen(
                    CoralCommands.moveAllWithoutCollisionPrep(
                        elevator, strafe, arm, () -> currentScoringPosition, true, () -> branch)),
            //         .until(
            //             () ->
            //                 CoralCommands.atPrepPosition(arm, currentScoringPosition)
            //                     && elevator.atPrepPosition(currentScoringPosition)))
            // .andThen(strafeTrackBranch),
            Commands.run(
                () -> RobotState.getInstance().setReadyToPrep(false))); // Lowkey a hacky workaround

    stateTriggers
        .get(SuperStructureState.PREP_SCORE_CORAL)
        .onTrue(
            Commands.runOnce(
                () ->
                    lockedScoringPosition =
                        currentScoringPosition)) // I believe we should lock in prep instead of
        // score.
        // Maybe condense this into the other command.
        .onTrue(new InstantCommand(() -> prepScore.schedule()))

        // State Transition
        .and(
            () ->
                (CoralCommands.atPrepPosition(arm, currentScoringPosition)
                    && elevator.atPrepPosition(currentScoringPosition)
                    && strafe.atPosition(strafe.strafeAlignGoal(() -> branch))
                    && scoreCoralRequest.getAsBoolean())) // at goal + score request
        .onTrue(setStateCommand(SuperStructureState.INTERMEDIATE_SCORE_CORAL));

    // If target scoring position changes while in prep state. Cancel and restart
    stateTriggers
        .get(SuperStructureState.PREP_SCORE_CORAL)
        .and(() -> currentScoringPosition != prevLoopScoringPosition)
        .onTrue(
            Commands.runOnce(
                () ->
                    lockedScoringPosition =
                        currentScoringPosition)) // I believe we should lock in prep instead of
        // score.
        .onTrue(
            new InstantCommand(() -> prepScore.cancel())
                .andThen(new InstantCommand(() -> prepScore.schedule())));

    Command intermediateArm =
        CoralCommands.intermediateScore(arm, elevator, () -> currentScoringPosition, true);

    stateTriggers
        .get(SuperStructureState.INTERMEDIATE_SCORE_CORAL)
        .onTrue(new InstantCommand(() -> RobotState.getInstance().setReadyToAutoScore(false)))
        .onTrue(intermediateArm.alongWith(strafe.holdCommand()).withName("Intermediate Score"))

        // State Transition
        // Gunner must manually step override into the scoring action here.
        .and(
            () ->
                ((CoralCommands.atIntermediatePosition(arm, currentScoringPosition))
                        && !(currentScoringPosition == ScoringPosition.ALGAE_REMOVAL_HIGH
                            || currentScoringPosition == ScoringPosition.ALGAE_REMOVAL_LOW))
                    || stepOverride
                    || finishDescoreRequest.getAsBoolean())
        .onTrue(setStateCommand(SuperStructureState.SCORE_CORAL));

    Command scoreFollowCommand =
        CoralCommands.setScoreFollowCommand(arm, elevator, () -> currentScoringPosition, true);
    // SCORE_CORAL
    stateTriggers
        .get(SuperStructureState.SCORE_CORAL)
        .whileTrue(
            Commands.either(
                    arm.setStateNaive(() -> Arm.AVOIDING_REEF)
                        .until(() -> arm.atPosition(Arm.AVOIDING_REEF)),
                    Commands.none(),
                    () ->
                        (lockedScoringPosition == ScoringPosition.L4
                            || lockedScoringPosition == ScoringPosition.ALGAE_REMOVAL_HIGH
                            || lockedScoringPosition == ScoringPosition.ALGAE_REMOVAL_LOW))
                // Actually runs scoring path
                .andThen(
                    CoralCommands.setScoreFollowCommand(
                        arm, elevator, () -> lockedScoringPosition, true))
                .withName("Score Follow Command"))
        // State Transition
        .and(
            () ->
                (CoralCommands.atScorePosition(arm, lockedScoringPosition)
                        & elevator.atScorePosition(lockedScoringPosition))
                    || stateTimer.hasElapsed(2)) // at goal + score request
        .onTrue(Commands.run(() -> CoralVisualizer.dropCoral()))
        // .onTrue(new InstantCommand(() -> elevator.setHomed(false)))
        // .onTrue(new InstantCommand(() -> strafe.setHomed(false)))
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // All ALGAE_INTAKE states (grouped to reduce redundancy)
    for (SuperStructureState algaeIntakeState :
        new SuperStructureState[] {
          SuperStructureState.ALGAE_GROUND_INTAKE,
          SuperStructureState.ALGAE_ICECREAM_INTAKE,
          SuperStructureState.ALGAE_REEF_INTAKE
        }) {
      stateTriggers
          .get(algaeIntakeState)
          // .onTrue(arm.setState(algaeIntakeState))
          // .onTrue(elevator.setState())
          // .onTrue(spin in?)
          .and(() -> RobotState.getInstance().isAlgaeAvailable())
          .onTrue(setStateCommand(SuperStructureState.ALGAE_STORE));
    }

    // ALGAE_INTAKE negate state transitions
    stateTriggers
        .get(SuperStructureState.ALGAE_GROUND_INTAKE)
        .and(algaeGroundRequest.negate())
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    stateTriggers
        .get(SuperStructureState.ALGAE_ICECREAM_INTAKE)
        .and(algaeIceCreamRequest.negate())
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    stateTriggers
        .get(SuperStructureState.ALGAE_REEF_INTAKE)
        .and(algaeReefRequest.negate())
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // ALGAE_STORE
    stateTriggers
        .get(SuperStructureState.ALGAE_STORE)
        // .whileTrue(algae.clampHoldingPiston())
        // .and(algae.pistonClamped())
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // The following two triggers may be able to be refactored, so keep that in mind
    stateTriggers
        .get(SuperStructureState.ALGAE_PROCESSER_PREP)
        // .onTrue(algae.setState(processor))
        // .onTrue(elevator.setState(processor))
        // .onTrue(algae.flywheel(revVoltage))
        // .and(everything at specified setpoints?)
        .and(algaeScoreRequest)
        .onTrue(setStateCommand(SuperStructureState.ALGAE_SCORE));

    stateTriggers
        .get(SuperStructureState.ALGAE_BARGE_PREP)
        // .onTrue(some algae solver code here???)
        // .onTrue(algae.setState(algaeSolve))
        // .onTrue(elevator.setState(algaeSolve))
        // .onTrue(algae.flywheel(revVoltage))
        // .and(everything at specified setpoints?)
        .and(algaeScoreRequest)
        .onTrue(setStateCommand(SuperStructureState.ALGAE_SCORE));

    stateTriggers
        .get(SuperStructureState.ALGAE_SCORE)
        // .whileTrue(algae.retractClampPiston())
        // .whileTrue(algae.pushLaunchPiston())
        .and(() -> !RobotState.getInstance().isAlgaeAvailable())
        .onTrue(setStateCommand(SuperStructureState.IDLE));
  }

  public void periodic() {
    setpointVisualizer.update(
        RobotState.getInstance().getElevatorSetpointMeters(),
        RobotState.getInstance().getStrafeSetpointMeters(),
        RobotState.getInstance().getArmSetpointRadians());

    realVisualizer.update(
        RobotState.getInstance().getElevatorHeightMeters(),
        RobotState.getInstance().getStrafePosMeters(),
        RobotState.getInstance().getArmAngleRads());

    if (DriverStation.isAutonomousEnabled()) {
      Logger.recordOutput("AutoPathHelper/ScoringLevel", AutoPathHelper.getScoringLevel());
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
        case -1:
          currentScoringPosition = ScoringPosition.ALGAE_REMOVAL_HIGH;
          break;
        case -2:
          currentScoringPosition = ScoringPosition.ALGAE_REMOVAL_LOW;
          break;
        default:
          break;
      }
    }

    prevLoopScoringPosition = currentScoringPosition;
    Logger.recordOutput(
        "SuperStructure/CoralPose",
        RobotState.getInstance()
            .getEstimatedPose()
            .transformBy(
                new Transform2d(
                    RobotState.robotRelativeToStrafeMeters(
                        RobotState.getInstance().getStrafePosMeters()),
                    0.0,
                    new Rotation2d(Math.PI / 2))));
    Logger.recordOutput("SuperStructure/BranchSelection", branch);
    Logger.recordOutput("SuperStructure/CurrentState", currentState);
    Logger.recordOutput("SuperStructure/PreviousState", previousState);
    Logger.recordOutput("SuperStructure/CurrentScoringPosition", currentScoringPosition);
    Logger.recordOutput("SuperStructure/LockedScoringPosition", lockedScoringPosition);
    Logger.recordOutput("SuperStructure/AtBranchPose", RobotState.getInstance().isAtBranchPose());
    Logger.recordOutput(
        "SuperStructure/ReadyToAutoScore", RobotState.getInstance().isReadyToAutoScore());
    RobotState.getInstance().setSuperStructureState(currentState);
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

  private Command setStateCommand(SuperStructureState state) {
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
    return Commands.either(
        setBranchPosition(BranchSelection.NONE),
        Commands.none(),
        () ->
            (currentScoringPosition == ScoringPosition.ALGAE_REMOVAL_LOW
                || currentScoringPosition == ScoringPosition.ALGAE_REMOVAL_HIGH));
  }
}

package frc.robot;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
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
import frc.robot.subsystems.SuperstructureVisualizer;
import java.util.HashMap;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class SuperStructure {

  public HashMap<SuperStructureState, Trigger> stateTriggers = new HashMap<>();

  public SuperStructureState currentState = SuperStructureState.IDLE;
  public SuperStructureState previousState = SuperStructureState.IDLE;
  public ScoringPosition currentScoringPosition = ScoringPosition.L4;
  public ScoringPosition prevLoopScoringPosition = ScoringPosition.L4;

  private RobotContainer robot;

  public final Strafe strafe;
  public final Arm arm;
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

  @AutoLogOutput(key = "SuperStructure/Requests/BailOutRequest")
  Trigger bailOutRequest;

  @AutoLogOutput(key = "SuperStructure/Requests/DunkRequest")
  Trigger dunkRequest;

  boolean stepOverride; // TODO TEST ONLY

  Trigger setL2ScoringPosition;
  Trigger setL3ScoringPosition;
  Trigger setL4ScoringPosition;

  private SuperstructureVisualizer setpointVisualizer =
      new SuperstructureVisualizer("SuperStructureSetpoint", new Color8Bit(Color.kHotPink));
  private SuperstructureVisualizer realVisualizer =
      new SuperstructureVisualizer("SuperStructureReal", null);

  @AutoLogOutput(key = "SuperStructure/AutoRequests/IntakeRequest")
  Trigger autoIntakeRequest =
      new Trigger(() -> AutoPathHelper.getIntakeRequest() && DriverStation.isAutonomousEnabled());

  @AutoLogOutput(key = "SuperStructure/AutoRequests/PrepCoralRequest")
  Trigger autoPrepCoralRequest =
      new Trigger(
          () -> AutoPathHelper.getPrepCoralRequest() && DriverStation.isAutonomousEnabled());

  @AutoLogOutput(key = "SuperStructure/AutoRequests/ScoreCoralRequest")
  Trigger autoScoreCoralRequest =
      new Trigger(
          () -> AutoPathHelper.getScoreCoralRequest() && DriverStation.isAutonomousEnabled());

  private Timer stateTimer = new Timer();

  public enum SuperStructureState {
    IDLE,
    INTAKE_GROUND_CORAL,
    EXTAKE_GROUND_CORAL,
    INTAKE_GROUND_CORAL_STOP,
    MICKEY_MOUSE_CORAL,
    INTAKE_CORAL_STOP,
    INTAKE_SPIN_BACKWARDS,
    INTAKE_CLAW_GRAB,

    PREP_SCORE_CORAL,
    INTERMEDIATE_SCORE_CORAL,
    SCORE_CORAL,
    BAIL_SCORE_CORAL,
    INTERMEDIATE_SCORE_AFTER_BAIL_CORAL,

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
    ALGAE_PROCESSER,
    ALGAE_BARGE,
    CORAL
  }

  public SuperStructure(RobotContainer robot) {
    /* Instantiate hashmap */
    this.robot = robot;
    this.arm = robot.arm;
    this.elevator = robot.elevator;
    this.groundIntake = robot.groundIntake;
    this.roller = robot.roller;
    this.strafe = robot.strafe;

    for (SuperStructureState state : SuperStructureState.values()) {
      stateTriggers.put(state, new Trigger(() -> getState() == state));
    }

    configureRequests();
    configureSetScoringBindings();
    configureStateBindings();

    stateTimer.start();

    System.out.println("Finish Superstructure Triggers");
  }

  public void configureRequests() {
    intakeRequest = robot.controller.rightTrigger().or(autoIntakeRequest);
    scoreCoralRequest = robot.gunner.rightTrigger().or(autoScoreCoralRequest);
    prepScoreCoralRequest = robot.gunner.leftTrigger().or(autoPrepCoralRequest);
    extakeRequest = robot.controller.leftTrigger();

    algaeReefRequest = robot.gunner.povRight();
    algaeGroundRequest = robot.gunner.povUp();
    algaeIceCreamRequest = robot.gunner.povUp();

    bargeRequest = robot.gunner.povDown();
    processorRequest = robot.gunner.povUpLeft();

    robot.gunner.povUp().onTrue(new InstantCommand(() -> stepOverride = true));

    overrideIdleRequest = robot.gunner.povDown().or(robot.controller.povDown());

    bailOutRequest = robot.gunner.leftBumper();
    dunkRequest = robot.gunner.rightBumper();

    setL2ScoringPosition = robot.gunner.a();
    setL3ScoringPosition = robot.gunner.x();
    setL4ScoringPosition = robot.gunner.y();
    homeRequest = robot.gunner.b();
  }

  public void configureSetScoringBindings() {
    setL2ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L2));
    setL3ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L3));
    setL4ScoringPosition.onTrue(setScoringPositionCommand(ScoringPosition.L4));
  }

  public void configureStateBindings() {
    for (Trigger trigger : stateTriggers.values()) {
      trigger.and(overrideIdleRequest).onTrue(setStateCommand(SuperStructureState.IDLE));
    }

    new Trigger(() -> DriverStation.isEnabled()).onTrue(setStateCommand(SuperStructureState.IDLE));

    stateTriggers
        .get(SuperStructureState.HOME_EVERYTHING)
        .whileTrue(
            Commands.parallel(elevator.elevatorHomeCommand(), CoralCommands.homeStrafe(arm, strafe))
                .andThen(
                    Commands.waitUntil(homeRequest.negate()),
                    this.setStateCommand(SuperStructureState.IDLE)))
        .and(() -> elevator.isHomed() && strafe.isHomed() && !homeRequest.getAsBoolean())
        .whileTrue(setStateCommand(previousState));

    // IDLE
    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(() -> RobotState.getInstance().getArmAngleRads() >= 0)
        .onTrue(roller.setIntakeMode(false))
        .onTrue(roller.setVoltage(0))
        .onTrue(elevator.setElevatorState(() -> Elevator.IDLE).withName("Elevator Idle"))
        .onTrue(
            Commands.either(
                CoralCommands.setArmAndStrafeStateAvoidingCollision(
                    strafe, arm, CoralPositions.IDLE),
                CoralCommands.setArmAndStrafeStateAvoidingCollision(
                    strafe, arm, CoralPositions.IDLE, true),
                () -> DriverStation.isAutonomousEnabled()))
        // .onTrue(
        //     Commands.either(
        //             Commands.waitUntil(() -> DriverStation.isEnabled())
        //                 .andThen(groundIntake.setVoltageState(-4).withTimeout(0.20)),
        //             Commands.none(),
        //             () -> !groundIntake.isDeployed())
        //         .andThen(Commands.runOnce(() -> groundIntake.setDeployed(true)))
        //         .andThen(groundIntake.setVoltageState(0))
        //         .withName("BRUH")) // Idle position

        // State Transition.
        .and(intakeRequest)
        .onTrue(setStateCommand(SuperStructureState.INTAKE_GROUND_CORAL));

    // Collision avoidance
    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(() -> RobotState.getInstance().getArmAngleRads() < 0)
        .onTrue(
            elevator
                .setElevatorState(() -> Elevator.INTAKE_CLAW_GRAB)
                .until(() -> elevator.atPosition(Elevator.INTAKE_CLAW_GRAB))
                .andThen(
                    CoralCommands.setArmAndStrafeStateAvoidingCollision(
                        strafe, arm, CoralPositions.IDLE)));

    // Transition to Home
    stateTriggers
        .get(SuperStructureState.IDLE)
        .and(
            () ->
                elevator.atPosition(Elevator.IDLE)
                    && CoralCommands.atPosition(strafe, arm, CoralPositions.IDLE))
        .and(() -> !elevator.isHomed() || !strafe.isHomed())
        // .and(() -> DriverStation.isEnabled())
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
        .and(() -> prepScoreCoralRequest.getAsBoolean())
        .onTrue(setStateCommand(SuperStructureState.PREP_SCORE_CORAL));

    // INTAKE_GROUND_CORAL
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL)
        .onTrue(elevator.setElevatorState(() -> Elevator.IDLE))
        .onTrue(
            CoralCommands.setArmAndStrafeStateAvoidingCollision(strafe, arm, CoralPositions.IDLE))
        // .onTrue(groundIntake.setGroundIntakeState(GroundIntake.INTAKING)) // Scoring position
        .onTrue(roller.setVoltage(Roller.INTAKE_VOLTAGE, Roller.INTAKE_FEEDER_VOLTAGE))
        .whileTrue(Commands.run(() -> CoralVisualizer.takeAutoCoral()))

        // State Transition
        .and(() -> RobotState.getInstance().isMickeyLimitSwitch() || stepOverride)
        .onTrue(roller.setVoltage(0, Roller.MICKEY_MOUSE_VOLTAGE))
        .onTrue(
            setStateCommand(SuperStructureState.INTAKE_CORAL_STOP)
                .beforeStarting(Commands.waitSeconds(0.4)));

    // GROUND INTAKE NEGATE CONDITION
    stateTriggers
        .get(SuperStructureState.INTAKE_GROUND_CORAL)
        // State Transition
        .and(intakeRequest.negate())
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // EXTAKE_GROUND_CORAL
    stateTriggers
        .get(SuperStructureState.EXTAKE_GROUND_CORAL)
        .onTrue(roller.setVoltage(-Roller.INTAKE_VOLTAGE, -Roller.INTAKE_VOLTAGE))
        // State Transition
        .and(extakeRequest.negate())
        .onTrue(setStateCommand(previousState));

    // INTAKE_CORAL_STOP. Moves Arm + Elevator to handoff position.
    stateTriggers
        .get(SuperStructureState.INTAKE_CORAL_STOP)
        .onTrue(roller.setFeederCurrent(40))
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
                    || stepOverride)
        .onTrue(arm.setVoltageState(0))
        .onTrue(Commands.runOnce(arm::stopArm, arm))
        .onTrue(setStateCommand(SuperStructureState.INTAKE_SPIN_BACKWARDS));

    // INTAKE_SPIN_BACKWARDS
    // Intially starts spinning backwards.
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
    // Elevator up, Arm moves more to slam against feeder plate to fully intake.
    stateTriggers
        .get(SuperStructureState.INTAKE_CLAW_GRAB)
        .onTrue(roller.setVoltage(0, Roller.INTAKE_CLAW_GRAB))
        .whileTrue(Commands.run(() -> CoralVisualizer.moveToArm()))
        .onTrue(
            elevator
                .setElevatorState(() -> Elevator.INTAKE_CLAW_GRAB)
                .alongWith(arm.setStateNaive(() -> Arm.INTAKE_CLAW_GRAB, true))
                .until(
                    () ->
                        (elevator.atPosition(Elevator.INTAKE_CLAW_GRAB)
                                && arm.atPosition(Arm.INTAKE_CLAW_GRAB))
                            || stateTimer.hasElapsed(1))
                .andThen(
                    Commands.parallel(
                            elevator.setElevatorState(
                                () -> RobotState.getInstance().getElevatorHeightMeters()),
                            arm.setStateNaive(() -> RobotState.getInstance().getArmAngleRads()),
                            strafe.setStateNaive(Strafe.IDLE + 0.03))
                        .until(() -> strafe.atPosition(Strafe.IDLE + 0.03)))
                .andThen(
                    elevator
                        .setElevatorState(() -> 0.265533)
                        .alongWith(
                            arm.setStateNaive(() -> RobotState.getInstance().getArmAngleRads()))
                        .until(() -> elevator.atPosition(0.265533)))
                .andThen(
                    arm.setStateNaive(() -> -1.2517 - Units.degreesToRadians(8), true)
                        .until(() -> arm.atPosition(-1.2517 - Units.degreesToRadians(8)))
                        .withTimeout(0.5))
                .andThen(arm.setStateNaive(() -> Arm.IDLE, true)))

        // State Transition
        .and(() -> stepOverride || (arm.atPosition(Arm.IDLE) || stateTimer.hasElapsed(5)))
        .onTrue(setStateCommand(SuperStructureState.IDLE));

    // PREP_SCORE
    // These two commands are needed in order for the state to loop into itself
    Command elevatorPrep = elevator.setPrepElevatorState(() -> currentScoringPosition);
    Command armPrep =
        CoralCommands.setPrepArmState(arm, strafe, () -> currentScoringPosition, true);

    stateTriggers
        .get(SuperStructureState.PREP_SCORE_CORAL)
        .onTrue(new InstantCommand(() -> elevatorPrep.schedule()))
        // move elevator and arm to scoring position
        .onTrue(new InstantCommand(() -> armPrep.schedule()))
        // State Transition
        .and(
            () ->
                (CoralCommands.atPrepPosition(strafe, arm, currentScoringPosition)
                        && elevator.atPrepPosition(currentScoringPosition)
                        && scoreCoralRequest.getAsBoolean())
                    || (DriverStation.isAutonomousEnabled()
                        && stateTimer.hasElapsed(3))) // at goal + score request
        .onTrue(setStateCommand(SuperStructureState.INTERMEDIATE_SCORE_CORAL));

    // If target scoring position changes while in prep state. Cancel and restart
    stateTriggers
        .get(SuperStructureState.PREP_SCORE_CORAL)
        .and(() -> currentScoringPosition != prevLoopScoringPosition)
        .onTrue(
            new InstantCommand(() -> elevatorPrep.cancel())
                .andThen(new InstantCommand(() -> elevatorPrep.schedule())))
        .onTrue(
            new InstantCommand(() -> armPrep.cancel())
                .andThen(new InstantCommand(() -> armPrep.schedule())));

    Command alignToReef = strafe.alignWithReef(() -> currentScoringPosition);
    Command intermediateArm =
        CoralCommands.intermediateScore(arm, elevator, () -> currentScoringPosition, true);

    /* Funny FLIPOUT Logic */
    Command flipOutFlipOut = Commands.none();

    // Commands.sequence(
    //         Commands.deadline(
    //             elevator
    //                 .setElevatorState(() -> Elevator.STICK_OUT)
    //                 .until(() -> elevator.atPosition(Elevator.STICK_OUT)),
    //             CoralCommands.setPrepArmState(arm, strafe, () -> currentScoringPosition, true)),
    //         Commands.parallel(
    //                 CoralCommands.setArmAndStrafeStateNaive(
    //                     strafe,
    //                     arm,
    //                     () -> RobotState.getInstance().getArmAngleRads(),
    //                     Strafe.PREPL3),
    //                 Commands.sequence(
    //                     elevator
    //                         .setElevatorState(
    //                             () -> RobotState.getInstance().getElevatorHeightMeters())
    //                         .until(() -> strafe.atPosition(Strafe.PREPL3)),
    //                     elevator
    //                         .setPrepElevatorState(() -> currentScoringPosition)
    //                         .withName("Prep Elevator")))
    //             .until(() -> elevator.atPrepPosition(currentScoringPosition)))
    //     .withName("Flip Out Flip Out");

    stateTriggers
        .get(SuperStructureState.INTERMEDIATE_SCORE_CORAL)
        .onTrue(
            new ConditionalCommand(
                    flipOutFlipOut,
                    Commands.none(),
                    () -> elevator.getAverageExtension() < Elevator.STICK_OUT)
                // .andThen(alignToReef)
                .andThen(intermediateArm.alongWith(strafe.holdCommand())))
        // State Transition)
        // .and(
        //     () ->
        //         CoralCommands.atIntermediatePosition(arm, currentScoringPosition)
        //             || stateTimer.hasElapsed(2))
        .and(dunkRequest)
        .or(
            () ->
                DriverStation.isAutonomousEnabled()
                    && (CoralCommands.atIntermediatePosition(arm, currentScoringPosition)))
        //             || stateTimer.hasElapsed(2)))
        .onTrue(setStateCommand(SuperStructureState.SCORE_CORAL));

    stateTriggers
        .get(SuperStructureState.BAIL_SCORE_CORAL)
        .onTrue(CoralCommands.setArmBailState(arm, () -> currentScoringPosition, true))
        .onTrue(strafe.holdCommand())
        .onTrue(elevator.setPrepElevatorState(() -> currentScoringPosition))
        .and(scoreCoralRequest)
        .onTrue(setStateCommand(SuperStructureState.INTERMEDIATE_SCORE_AFTER_BAIL_CORAL));

    stateTriggers
        .get(SuperStructureState.BAIL_SCORE_CORAL)
        // State Transition
        .and(() -> currentScoringPosition != prevLoopScoringPosition)
        .or(prepScoreCoralRequest)
        .onTrue(setStateCommand(SuperStructureState.PREP_SCORE_CORAL));

    stateTriggers
        .get(SuperStructureState.INTERMEDIATE_SCORE_CORAL)
        .and(bailOutRequest)
        .onTrue(setStateCommand(SuperStructureState.BAIL_SCORE_CORAL));

    stateTriggers
        .get(SuperStructureState.INTERMEDIATE_SCORE_AFTER_BAIL_CORAL)
        .onTrue(
            CoralCommands.intermediateScore(arm, elevator, () -> currentScoringPosition, true)
                .alongWith(strafe.holdCommand()))
        .and(dunkRequest)
        .or(
            () ->
                DriverStation.isAutonomousEnabled()
                    && (CoralCommands.atIntermediatePosition(arm, currentScoringPosition)))
        //             || stateTimer.hasElapsed(2)))
        .onTrue(setStateCommand(SuperStructureState.SCORE_CORAL));

    stateTriggers
        .get(SuperStructureState.INTERMEDIATE_SCORE_AFTER_BAIL_CORAL)
        .and(bailOutRequest)
        .onTrue(setStateCommand(SuperStructureState.BAIL_SCORE_CORAL));

    // SCORE_CORAL
    stateTriggers
        .get(SuperStructureState.SCORE_CORAL)
        .whileTrue(
            // Anti Arm Collision For L4
            Commands.either(
                    arm.setStateNaive(() -> Arm.AVOIDING_REEF)
                        .until(() -> arm.atPosition(Arm.AVOIDING_REEF)),
                    Commands.none(),
                    () -> currentScoringPosition == ScoringPosition.L4)
                // Actually runs scoring path
                .andThen(
                    CoralCommands.setScoreFollowCommand(
                        arm, elevator, () -> currentScoringPosition, true)))
        // State Transition
        .and(
            () ->
                (CoralCommands.atScorePosition(arm, currentScoringPosition)
                        && elevator.atScorePosition(currentScoringPosition))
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

    prevLoopScoringPosition = currentScoringPosition;
    Logger.recordOutput("SuperStructure/CurrentState", currentState);
    Logger.recordOutput("SuperStructure/PreviousState", previousState);
    Logger.recordOutput("SuperStructure/CurrentScoringPosition", currentScoringPosition);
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
}

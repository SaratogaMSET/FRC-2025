package frc.robot.commands.Coral;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SelectCommand;
import frc.robot.RobotState;
import frc.robot.RobotState.ArmStrafeState;
import frc.robot.SuperStructure.BranchSelection;
import frc.robot.SuperStructure.ScoringPosition;
import frc.robot.commands.SuperStructure.FollowCommand;
import frc.robot.subsystems.Coral.Arm.Arm;
import frc.robot.subsystems.Coral.Strafe.Strafe;
import frc.robot.subsystems.Elevator.Elevator;
import java.util.Map;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class CoralCommands {

  public static class CoralPositions {
    public static final ArmStrafeState IDLE = new ArmStrafeState(Arm.IDLE, Strafe.IDLE);
    public static final ArmStrafeState TRANSFER = new ArmStrafeState(Arm.TRANSFER, Strafe.TRANSFER);
    public static final ArmStrafeState PREPL4 = new ArmStrafeState(Arm.PREPL4, Strafe.PREPL4);
    public static final ArmStrafeState PREPL3 = new ArmStrafeState(Arm.PREPL3, Strafe.PREPL3);
    public static final ArmStrafeState PREPL2 = new ArmStrafeState(Arm.PREPL2, Strafe.PREPL2);

    public static final ArmStrafeState HOME = new ArmStrafeState(Arm.HOME, Strafe.HOME);

    public static final ArmStrafeState PREP_ALGAE_REMOVAL_LOW =
        new ArmStrafeState(Arm.PREP_ALGAE_REMOVAL_LOW, Strafe.IDLE);
    public static final ArmStrafeState PREP_ALGAE_REMOVAL_HIGH =
        new ArmStrafeState(Arm.PREP_ALGAE_REMOVAL_HIGH, Strafe.IDLE);

    public static final ArmStrafeState INTERMEDIATE_ALGAE_REMOVAL_LOW =
        new ArmStrafeState(Arm.INTERMEDIATE_ALGAE_REMOVAL_LOW, Strafe.IDLE);
    public static final ArmStrafeState INTERMEDIATE_ALGAE_REMOVAL_HIGH =
        new ArmStrafeState(Arm.INTERMEDIATE_ALGAE_REMOVAL_HIGH, Strafe.IDLE);

    /* DO NOT RUN TS */
    public static final ArmStrafeState SCOREL4 = new ArmStrafeState(Arm.SCOREL4, 0);
    public static final ArmStrafeState SCOREL3 = new ArmStrafeState(Arm.SCOREL3, 0);
    public static final ArmStrafeState SCOREL2 = new ArmStrafeState(Arm.SCOREL2, 0);
  }

  // There are 2 types of collisions, one involves colliding with micky mouse and one involves
  // colliding with feeder.
  // Feeder's anticollsion elevator height is much lower thaan micky's. Micky's is what was initally
  // implementeted here.
  // There is a little pocket between the feeder and micky arm collision positions that we want to
  // be IDLE for the arm, thus this implementation
  // is necessary
  private enum CollisionCase {
    UNFEASABLE_SETPOINT_FEEDER, // this position would collide with feedeR
    UNFEASABLE_SETPOINT_MICKY, // This position would collide with micky mouse

    MICKY_TO_POCKET,
    MICKY_TO_ANTICOLLISION,

    POCKET_TO_MICKY,
    POCKET_TO_ANTICOLLISION,

    ANTICOLLISION_TO_POCKET,
    ANTICOLLISION_TO_MICKY,

    NO_COLLISION
  }

  Alert unfeasableSetpointAlert =
      new Alert("Unfeasable Setpoint in universal move", Alert.AlertType.kWarning);

  /**
   * Assumes no collision will occur. DO NOT RUN THIS UNLESS YOU'RE SURE THERES NO COLLISION
   *
   * <p>Implement this to deprecate forever:
   * https://www.chiefdelphi.com/t/controlling-a-wrist-on-an-elevator-while-avoiding-collisions/483756/36
   *
   * @param strafe subsystem
   * @param arm subsystem
   * @param armAngle radians
   * @param strafeDistance meters
   * @param slow true = slow
   * @return
   */
  public static Command setArmAndStrafeStateNaive(
      Strafe strafe, Arm arm, DoubleSupplier armAngle, double strafeDistance, boolean slow) {
    return Commands.parallel(
            strafe.setStateNaive(() -> strafeDistance), arm.setStateNaive(armAngle, slow))
        .withName("Set Arm and Strafe State Naive");
  }

  /**
   * Assumes no collision will occur. DO NOT RUN THIS UNLESS YOU'RE SURE THERES NO COLLISION
   *
   * <p>Implement this to deprecate forever:
   * https://www.chiefdelphi.com/t/controlling-a-wrist-on-an-elevator-while-avoiding-collisions/483756/36
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   * @param claw True = open, False = close
   * @return Command Factory
   */
  public static Command setArmAndStrafeStateNaive(
      Strafe strafe, Arm arm, DoubleSupplier armAngle, double strafeDistance) {
    return setArmAndStrafeStateNaive(strafe, arm, armAngle, strafeDistance, false);
  }

  /**
   * Assumes no collision will occur. DO NOT RUN THIS UNLESS YOU'RE SURE THERES NO COLLISION
   *
   * <p>Implement this to deprecate forever:
   * https://www.chiefdelphi.com/t/controlling-a-wrist-on-an-elevator-while-avoiding-collisions/483756/36
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   * @param claw True = open, False = close
   * @return Command Factory
   */
  public static Command setArmAndStrafeStateNaive(Strafe strafe, Arm arm, ArmStrafeState state) {
    return setArmAndStrafeStateNaive(
        strafe, arm, () -> state.armAngleRad(), state.strafeDistanceMeters());
  }

  public static Command setArmAndStrafeStateNaive(
      Strafe strafe, Arm arm, ArmStrafeState state, boolean slow) {
    return setArmAndStrafeStateNaive(
        strafe, arm, () -> state.armAngleRad(), state.strafeDistanceMeters(), slow);
  }

  /**
   * SHOULD BE CALLED 99% OF TIME FOR EVERY ARM MOVEMENT WHERE WE ARE NOT sCONFIDENT THAT THE ARM
   * CAN MOVE WITHOUT COLLIDING INTO THE ALGAE SHOOTER.
   *
   * <p>Moves Laterator to 0 before moving the Arm
   *
   * <p>Holds Arm in place after scoring position
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   * @return Command Factory
   */
  public static Command setArmAndStrafeStateAvoidingCollision(
      Strafe strafe, Arm arm, double armAngle, double strafeDistance) {
    return setArmAndStrafeStateAvoidingCollision(strafe, arm, armAngle, strafeDistance, false);
  }

  public static Command setArmAndStrafeStateAvoidingCollision(
      Strafe strafe, Arm arm, double armAngle, double strafeDistance, boolean slow) {
    return setArmAndStrafeStateNaive(
            strafe,
            arm,
            () -> RobotState.getInstance().getArmAngleRads(),
            Strafe.AVOIDING_COLLISIONS,
            slow)
        // Hold Arm in place to Laterator avoiding position
        .until(() -> strafe.atPosition(Strafe.AVOIDING_COLLISIONS))
        // Laterator at avoiding collision
        .andThen(
            setArmAndStrafeStateNaive(
                strafe,
                arm,
                () -> armAngle,
                Strafe.AVOIDING_COLLISIONS,
                slow)) // Arm to Goal with laterator avoiding collision
        .until(() -> arm.atPosition(armAngle)) // Arm at Goal
        .andThen(
            setArmAndStrafeStateNaive(
                strafe, arm, () -> armAngle, strafeDistance)) // Move laterator to Goal. Never ends
        .withName("Collision Check Arm and Strafe Set State");
  }

  /**
   * SHOULD BE CALLED 99% OF TIME FOR EVERY ARM MOVEMENT WHERE WE ARE NOT sCONFIDENT THAT THE ARM
   * CAN MOVE WITHOUT COLLIDING INTO THE ALGAE SHOOTER.
   *
   * <p>Moves Laterator to 0 before moving the Arm
   *
   * <p>Holds Arm in place after scoring position
   *
   * <p>ArmStrafeState holds: armAngleRad, strafeDistanceMeters
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   * @return Command Factory
   */
  public static Command setArmAndStrafeStateAvoidingCollision(
      Strafe strafe, Arm arm, ArmStrafeState state) {
    return setArmAndStrafeStateAvoidingCollision(
        strafe, arm, state.armAngleRad(), state.strafeDistanceMeters());
  }

  /**
   * SHOULD BE CALLED 99% OF TIME FOR EVERY ARM MOVEMENT WHERE WE ARE NOT sCONFIDENT THAT THE ARM
   * CAN MOVE WITHOUT COLLIDING INTO THE ALGAE SHOOTER.
   *
   * <p>Moves Laterator to 0 before moving the Arm
   *
   * <p>Holds Arm in place after scoring position
   *
   * <p>ArmStrafeState holds: armAngleRad, strafeDistanceMeters
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   * @return Command Factory
   */
  public static Command setArmAndStrafeStateAvoidingCollision(
      Strafe strafe, Arm arm, ArmStrafeState state, boolean slow) {
    return setArmAndStrafeStateAvoidingCollision(
        strafe, arm, state.armAngleRad(), state.strafeDistanceMeters(), slow);
  }

  public static ArmStrafeState scoringPositionToPrep(Supplier<ScoringPosition> state) {
    return switch (state.get()) {
      case L2 -> CoralPositions.PREPL2;
      case L3 -> CoralPositions.PREPL3;
      case L4 -> CoralPositions.PREPL4;
      case ALGAE_REMOVAL_HIGH -> CoralPositions.PREP_ALGAE_REMOVAL_HIGH;
      case ALGAE_REMOVAL_LOW -> CoralPositions.PREP_ALGAE_REMOVAL_LOW;
      default -> CoralPositions.PREPL3;
    };
    // if (state.get() == ScoringPosition.L2) return CoralPositions.PREPL2;
    // if (state.get() == ScoringPosition.L3) return CoralPositions.PREPL3;
    // if (state.get() == ScoringPosition.L4) return CoralPositions.PREPL4;
    // return null;
  }

  // public static Command setPrepArmState(
  //     Arm arm, Strafe strafe, Supplier<ScoringPosition> state, boolean slow) {
  //   return Commands.defer(
  //       () -> {
  //         if (state.get() == ScoringPosition.L2)
  //           return CoralCommands.setArmAndStrafeStateAvoidingCollision(
  //               strafe,
  //               arm,
  //               CoralPositions.PREPL2.armAngleRad(),
  //               CoralPositions.PREPL2.strafeDistanceMeters(),
  //               slow);
  //         // return arm.setStateNaive(CoralPositions.PREPL2.armAngleRad(), slow);
  //         if (state.get() == ScoringPosition.L3)
  //           return CoralCommands.setArmAndStrafeStateAvoidingCollision(
  //               strafe,
  //               arm,
  //               CoralPositions.PREPL3.armAngleRad(),
  //               CoralPositions.PREPL3.strafeDistanceMeters(),
  //               slow);
  //         // return arm.setStateNaive(CoralPositions.PREPL3.armAngleRad(), slow);
  //         if (state.get() == ScoringPosition.L4)
  //           return CoralCommands.setArmAndStrafeStateAvoidingCollision(
  //               strafe,
  //               arm,
  //               CoralPositions.PREPL4.armAngleRad(),
  //               CoralPositions.PREPL4.strafeDistanceMeters(),
  //               slow);
  //         // return arm.setStateNaive(CoralPositions.PREPL4.armAngleRad(), slow);
  //         return new InstantCommand();
  //       },
  //       Set.of(arm, strafe));
  // }

  public static Command setArmBailState(Arm arm, Supplier<ScoringPosition> state, boolean slow) {
    return Commands.defer(
        () -> {
          if (state.get() == ScoringPosition.L2)
            return arm.setStateNaive(() -> CoralPositions.PREPL2.armAngleRad(), slow);
          if (state.get() == ScoringPosition.L3)
            return arm.setStateNaive(() -> CoralPositions.PREPL3.armAngleRad(), slow);
          if (state.get() == ScoringPosition.L4)
            return arm.setStateNaive(() -> CoralPositions.PREPL4.armAngleRad(), slow);
          return new InstantCommand();
        },
        Set.of(arm));
  }

  /**
   * BE ABSOLUTELY CERTAIN THIS WILL NOT COLLIDE WITH ANYTHING
   *
   * @param strafe
   * @param arm
   * @param state
   * @return
   */
  public static Command setScoreArmState(Arm arm, Supplier<ScoringPosition> state, boolean slow) {
    return Commands.defer(
        () -> {
          if (state.get() == ScoringPosition.L2)
            return arm.setStateNaive(() -> CoralPositions.SCOREL2.armAngleRad(), slow);
          if (state.get() == ScoringPosition.L3)
            return arm.setStateNaive(() -> CoralPositions.SCOREL3.armAngleRad(), slow);
          if (state.get() == ScoringPosition.L4)
            return arm.setStateNaive(() -> CoralPositions.SCOREL4.armAngleRad(), slow);
          return new InstantCommand();
        },
        Set.of(arm));
  }

  /**
   * @param state
   * @return
   */
  public static boolean atPrepPosition(Arm arm, ScoringPosition state) {
    return switch (state) {
      case L2 -> arm.atPosition(CoralPositions.PREPL2);
      case L3 -> arm.atPosition(CoralPositions.PREPL3);
      case L4 -> arm.atPosition(CoralPositions.PREPL4);
      case ALGAE_REMOVAL_HIGH -> arm.atPosition(CoralPositions.PREP_ALGAE_REMOVAL_HIGH);
      case ALGAE_REMOVAL_LOW -> arm.atPosition(CoralPositions.PREP_ALGAE_REMOVAL_LOW);
      default -> false;
    };
    // if (state == ScoringPosition.L2) return arm.atPosition(CoralPositions.PREPL2);
    // if (state == ScoringPosition.L3) return arm.atPosition(CoralPositions.PREPL3);
    // if (state == ScoringPosition.L4) return arm.atPosition(CoralPositions.PREPL4);
    // return false;
  }

  public static boolean atScorePosition(Arm arm, ScoringPosition state) {
    return switch (state) {
      case L2 -> arm.atPosition(CoralPositions.SCOREL2);
      case L3 -> arm.atPosition(CoralPositions.SCOREL3);
      case L4 -> arm.atPosition(CoralPositions.SCOREL4);
      case ALGAE_REMOVAL_HIGH -> arm.atPosition(Arm.AVOIDING_REEF);
      case ALGAE_REMOVAL_LOW -> arm.atPosition(Arm.AVOIDING_REEF);
      default -> false;
    };
    // if (state == ScoringPosition.L2) return arm.atPosition(CoralPositions.SCOREL2);
    // if (state == ScoringPosition.L3) return arm.atPosition(CoralPositions.SCOREL3);
    // if (state == ScoringPosition.L4) return arm.atPosition(CoralPositions.SCOREL4);
    // return false;
  }

  public static boolean atIntermediatePosition(Arm arm, ScoringPosition state) {
    // if (state == ScoringPosition.L2) return arm.atPosition(Arm.INTERMEDIATE_SCOREL2);
    // if (state == ScoringPosition.L3) return arm.atPosition(Arm.INTERMEDIATE_SCOREL3);
    // if (state == ScoringPosition.L4) return arm.atPosition(Arm.INTERMEDIATE_SCOREL4);
    // return false;
    return switch (state) {
      case L2 -> arm.atPosition(Arm.INTERMEDIATE_SCOREL2);
      case L3 -> arm.atPosition(Arm.INTERMEDIATE_SCOREL3);
      case L4 -> arm.atPosition(Arm.INTERMEDIATE_SCOREL4);
      case ALGAE_REMOVAL_HIGH -> arm.atPosition(Arm.INTERMEDIATE_ALGAE_REMOVAL_HIGH);
      case ALGAE_REMOVAL_LOW -> arm.atPosition(Arm.INTERMEDIATE_ALGAE_REMOVAL_LOW);
      default -> false;
    };
  }

  public static boolean atPosition(Strafe strafe, Arm arm, ArmStrafeState state) {
    return arm.atPosition(state.armAngleRad()) && strafe.atPosition(state.strafeDistanceMeters());
  }

  public static Command setScoreFollowCommand(
      Arm arm, Elevator elevator, Supplier<ScoringPosition> state, boolean slow) {
    return Commands.defer(
            () -> {
              if (state.get() == ScoringPosition.L2)
                return new FollowCommand(
                    arm,
                    elevator,
                    RobotState.coralScorePoses(
                        Arm.INTERMEDIATE_SCOREL2, Elevator.PREPL2, Arm.SCOREL2, Elevator.SCOREL2),
                    slow);
              if (state.get() == ScoringPosition.L3)
                return new FollowCommand(
                    arm,
                    elevator,
                    RobotState.coralScorePoses(
                        Arm.INTERMEDIATE_SCOREL3, Elevator.PREPL3, Arm.SCOREL3, Elevator.SCOREL3),
                    slow);
              if (state.get() == ScoringPosition.L4)
                return new FollowCommand(
                    arm,
                    elevator,
                    RobotState.coralScorePoses(
                        Arm.AVOIDING_REEF, Elevator.PREPL4, Arm.SCOREL4, Elevator.SCOREL4),
                    slow);
              if (state.get() == ScoringPosition.ALGAE_REMOVAL_HIGH
                  || state.get() == ScoringPosition.ALGAE_REMOVAL_LOW)
                return Commands.waitSeconds(0.3);
              return new InstantCommand();
            },
            Set.of(arm, elevator))
        .withName("Score Follow Command");
  }

  public static Command intermediateScore(
      Arm arm, Elevator elevator, Supplier<ScoringPosition> state, boolean slow) {
    return Commands.defer(
            () -> {
              if (state.get() == ScoringPosition.L2)
                return arm.setStateNaive(() -> Arm.INTERMEDIATE_SCOREL2, slow)
                    .alongWith(elevator.setElevatorState(() -> Elevator.PREPL2));
              if (state.get() == ScoringPosition.L3)
                return arm.setStateNaive(() -> Arm.INTERMEDIATE_SCOREL3, slow)
                    .alongWith(elevator.setElevatorState(() -> Elevator.PREPL3));
              if (state.get() == ScoringPosition.L4)
                return arm.setStateNaive(() -> Arm.INTERMEDIATE_SCOREL4, slow)
                    .alongWith(elevator.setElevatorState(() -> Elevator.PREPL4));
              if (state.get() == ScoringPosition.ALGAE_REMOVAL_HIGH)
                return arm.setStateNaive(() -> Arm.INTERMEDIATE_ALGAE_REMOVAL_HIGH, slow)
                    .alongWith(
                        elevator.setElevatorState(() -> Elevator.INTERMEDIATE_ALGAE_REMOVAL_HIGH));
              if (state.get() == ScoringPosition.ALGAE_REMOVAL_LOW)
                return arm.setStateNaive(() -> Arm.INTERMEDIATE_ALGAE_REMOVAL_LOW, slow)
                    .alongWith(
                        elevator.setElevatorState(() -> Elevator.INTERMEDIATE_ALGAE_REMOVAL_LOW));
              return new InstantCommand();
            },
            Set.of(arm, elevator))
        .withName("Intermediate Score");
  }

  public static Command homeStrafe(Arm arm, Strafe strafe) {
    return arm.setStateNaive(() -> RobotState.getInstance().getArmAngleRads())
        .withDeadline(strafe.home())
        .withName("Home Strafe");
  }

  public static Command elevAndArmUntilPosition(
      Elevator elevator, Arm arm, Supplier<Double> meters, DoubleSupplier armAngle, boolean slow) {
    return elevator.stateUntilPosition(meters).alongWith(arm.naiveUntilPosition(armAngle, slow));
  }

  public static boolean isMicky(double armAngleRad) {
    return armAngleRad < (Arm.ARM_COLLISION_MICKY - Units.degreesToRadians(3));
  }

  public static boolean isPocket(double armAngleRad) {
    return armAngleRad > Arm.ARM_COLLISION_MICKY - Units.degreesToRadians(3)
        && armAngleRad < Arm.ARM_COLLISION_FEEDER_UPPER + Units.degreesToRadians(3);
  }

  public static boolean isAntiCollision(double armAngleRad) {
    return armAngleRad > Arm.ARM_COLLISION_FEEDER_UPPER;
  }

  /**
   * Function that returns what collision case the robot is in based on current position and
   * setpoint position Each case requires a different command to be run to avoid collision/be run
   * faster
   *
   * @param elevator
   * @param strafe
   * @param arm
   * @param position
   * @param elevMeters
   * @param slow
   * @return
   */
  private static CollisionCase collisionCase(
      Elevator elevator,
      Strafe strafe,
      Arm arm,
      ArmStrafeState position,
      double elevMeters,
      boolean slow) {

    // If Arm wants to be inside the pocket to but elevator setpoint is too low.
    if (isPocket(position.armAngleRad()) && elevMeters < Elevator.NO_COLLISION_FEEDER) {
      Logger.recordOutput("SuperStructure/UniversalMoveCase", "Unfeasable Setpoint Feeder");
      Logger.recordOutput("SuperStructure/Debug/isPocket", isPocket(position.armAngleRad()));
      Logger.recordOutput(
          "SuperStructure/Debug/elevatorLow?", elevMeters < Elevator.NO_COLLISION_FEEDER);
      return CollisionCase.UNFEASABLE_SETPOINT_FEEDER;
    }

    // If combined setpoint will collide with Micky.
    if (isMicky(position.armAngleRad()) && elevMeters < Elevator.NO_COLLISION_MICKY) {
      Logger.recordOutput("SuperStructure/UniversalMoveCase", "Unfeasable Setpoint Micky");
      return CollisionCase.UNFEASABLE_SETPOINT_MICKY;
    }

    if (isMicky(RobotState.getInstance().getArmAngleRads()) && isPocket(position.armAngleRad())) {
      Logger.recordOutput("SuperStructure/UniversalMoveCase", "Micky to pocket");
      return CollisionCase.MICKY_TO_POCKET;
    }

    if (isMicky(RobotState.getInstance().getArmAngleRads())
        && isAntiCollision(position.armAngleRad())) {
      Logger.recordOutput("SuperStructure/UniversalMoveCase", "Micky to anticollision");
      return CollisionCase.MICKY_TO_ANTICOLLISION;
    }

    if (isPocket(RobotState.getInstance().getArmAngleRads()) && isMicky(position.armAngleRad())) {
      Logger.recordOutput("SuperStructure/UniversalMoveCase", "Pocket to micky");
      return CollisionCase.POCKET_TO_MICKY;
    }

    if (isPocket(RobotState.getInstance().getArmAngleRads())
        && isAntiCollision(position.armAngleRad())) {
      Logger.recordOutput("SuperStructure/UniversalMoveCase", "Pocket to anticollision");
      return CollisionCase.POCKET_TO_ANTICOLLISION;
    }

    if (isAntiCollision(RobotState.getInstance().getArmAngleRads())
        && isPocket(position.armAngleRad())) {
      Logger.recordOutput("SuperStructure/UniversalMoveCase", "Anticollision to pocket");
      return CollisionCase.ANTICOLLISION_TO_POCKET;
    }

    if (isAntiCollision(RobotState.getInstance().getArmAngleRads())
        && isMicky(position.armAngleRad())) {
      Logger.recordOutput("SuperStructure/UniversalMoveCase", "Anticollision to micky");
      return CollisionCase.ANTICOLLISION_TO_MICKY;
    }

    if (isAntiCollision(RobotState.getInstance().getArmAngleRads())
        && isAntiCollision(position.armAngleRad())) {
      Logger.recordOutput("SuperStructure/UniversalMoveCase", "No Collision");
      return CollisionCase.NO_COLLISION;
    }

    Logger.recordOutput("SuperStructure/UniversalMoveCase", "No collision");
    return CollisionCase.NO_COLLISION;
  }

  public static Command moveAllWithoutCollision(
      Elevator elevator,
      Strafe strafe,
      Arm arm,
      ArmStrafeState position,
      double elevMeters,
      boolean slow) {

    double armRads = position.armAngleRad();
    double strafeMeters = position.strafeDistanceMeters();
    return new SelectCommand<>(
            Map.ofEntries(
                Map.entry(
                    CollisionCase.MICKY_TO_POCKET,
                    mickyToPocket(elevator, strafe, arm, position, elevMeters, slow)),
                Map.entry(
                    CollisionCase.MICKY_TO_ANTICOLLISION,
                    mickyToAntiCollision(elevator, strafe, arm, position, elevMeters, slow)),
                Map.entry(
                    CollisionCase.POCKET_TO_MICKY,
                    pocketToMicky(elevator, strafe, arm, position, elevMeters, slow)),
                Map.entry(
                    CollisionCase.POCKET_TO_ANTICOLLISION,
                    pocketToAntiCollision(elevator, strafe, arm, position, elevMeters, slow)),
                Map.entry(
                    CollisionCase.ANTICOLLISION_TO_POCKET,
                    antiCollisionToPocket(elevator, strafe, arm, position, elevMeters, slow)),
                Map.entry(
                    CollisionCase.ANTICOLLISION_TO_MICKY,
                    antiCollisionToMicky(elevator, strafe, arm, position, elevMeters, slow)),
                Map.entry(
                    CollisionCase.NO_COLLISION,
                    setArmAndStrafeStateAvoidingCollision(strafe, arm, armRads, strafeMeters, slow)
                        .alongWith(elevator.setElevatorState(() -> elevMeters))),
                Map.entry(CollisionCase.UNFEASABLE_SETPOINT_MICKY, Commands.none()),
                Map.entry(CollisionCase.UNFEASABLE_SETPOINT_FEEDER, Commands.none())),
            () -> collisionCase(elevator, strafe, arm, position, elevMeters, slow))
        .withName("Move All Without Collision");
  }

  // NFEASABLE_SETPOINT_FEEDER, // this position would collide with feedeR
  // UNFEASABLE_SETPOINT_MICKY, // This position would collide with micky mouse

  // MICKY_TO_POCKET,
  // MICKY_TO_ANTICOLLISION,

  // POCKET_TO_MICKY,
  // POCKET_TO_ANTICOLLISION,

  // ANTICOLLISION_TO_POCKET,
  // ANTICOLLISION_TO_MICKY,

  // NO_COLLISION

  public static Command mickyToPocket(
      Elevator elevator,
      Strafe strafe,
      Arm arm,
      ArmStrafeState targetPosition,
      double targetElevMeters,
      boolean slow) {

    double armRads = targetPosition.armAngleRad();
    double strafeMeters = targetPosition.strafeDistanceMeters();
    return elevator
        .stateUntilPosition(() -> Elevator.NO_COLLISION_MICKY)
        .deadlineFor(arm.holdPosition())
        .unless(
            () -> RobotState.getInstance().getElevatorHeightMeters() > Elevator.NO_COLLISION_MICKY)
        .andThen(
            Commands.parallel(
                Commands.waitUntil(
                        () -> RobotState.getInstance().getArmAngleRads() >= Arm.ARM_COLLISION_MICKY)
                    .andThen(elevator.setElevatorState(() -> targetElevMeters)),
                setArmAndStrafeStateAvoidingCollision(strafe, arm, armRads, strafeMeters, slow)));
  }

  public static Command mickyToAntiCollision(
      Elevator elevator,
      Strafe strafe,
      Arm arm,
      ArmStrafeState targetPosition,
      double targetElevMeters,
      boolean slow) {

    double armRads = targetPosition.armAngleRad();
    double strafeMeters = targetPosition.strafeDistanceMeters();
    return elevator
        .stateUntilPosition(() -> Elevator.NO_COLLISION_MICKY)
        .deadlineFor(arm.holdPosition())
        .unless(
            () -> RobotState.getInstance().getElevatorHeightMeters() > Elevator.NO_COLLISION_MICKY)
        .andThen(
            Commands.parallel(
                elevator.setElevatorState(() -> targetElevMeters),
                setArmAndStrafeStateAvoidingCollision(strafe, arm, armRads, strafeMeters, slow)));
  }

  public static Command pocketToMicky(
      Elevator elevator,
      Strafe strafe,
      Arm arm,
      ArmStrafeState targetPosition,
      double targetElevMeters,
      boolean slow) {

    double armRads = targetPosition.armAngleRad();
    double strafeMeters = targetPosition.strafeDistanceMeters();
    return elevator
        .stateUntilPosition(() -> Elevator.NO_COLLISION_MICKY)
        .deadlineFor(arm.holdPosition())
        .unless(
            () -> RobotState.getInstance().getElevatorHeightMeters() > Elevator.NO_COLLISION_MICKY)
        .andThen(
            Commands.parallel(
                elevator.setElevatorState(() -> targetElevMeters),
                setArmAndStrafeStateAvoidingCollision(strafe, arm, armRads, strafeMeters, slow)));
  }

  public static Command pocketToAntiCollision(
      Elevator elevator,
      Strafe strafe,
      Arm arm,
      ArmStrafeState targetPosition,
      double targetElevMeters,
      boolean slow) {

    double armRads = targetPosition.armAngleRad();
    double strafeMeters = targetPosition.strafeDistanceMeters();
    return elevator
        .stateUntilPosition(() -> Elevator.NO_COLLISION_FEEDER)
        .deadlineFor(arm.holdPosition())
        .unless(
            () -> RobotState.getInstance().getElevatorHeightMeters() > Elevator.NO_COLLISION_FEEDER)
        .andThen(
            Commands.parallel(
                elevator.setElevatorState(() -> targetElevMeters),
                setArmAndStrafeStateAvoidingCollision(strafe, arm, armRads, strafeMeters, slow)));
  }

  public static Command antiCollisionToPocket(
      Elevator elevator,
      Strafe strafe,
      Arm arm,
      ArmStrafeState targetPosition,
      double targetElevMeters,
      boolean slow) {
    double armRads = targetPosition.armAngleRad();
    double strafeMeters = targetPosition.strafeDistanceMeters();
    return Commands.deadline(
            elevator.stateUntilPosition(() -> Elevator.NO_COLLISION_FEEDER),
            setArmAndStrafeStateAvoidingCollision(
                strafe, arm, Arm.ARM_COLLISION_FEEDER_UPPER, strafeMeters, slow))
        .unless(
            () -> RobotState.getInstance().getElevatorHeightMeters() > Elevator.NO_COLLISION_FEEDER)
        .andThen(
            Commands.parallel(
                elevator.setElevatorState(() -> targetElevMeters),
                setArmAndStrafeStateAvoidingCollision(strafe, arm, armRads, strafeMeters, slow)));
  }

  public static Command antiCollisionToMicky(
      Elevator elevator,
      Strafe strafe,
      Arm arm,
      ArmStrafeState targetPosition,
      double targetElevMeters,
      boolean slow) {

    double armRads = targetPosition.armAngleRad();
    double strafeMeters = targetPosition.strafeDistanceMeters();

    return Commands.sequence(
        Commands.deadline(
                elevator.stateUntilPosition(() -> Elevator.NO_COLLISION_FEEDER),
                setArmAndStrafeStateAvoidingCollision(
                    strafe, arm, Arm.ARM_COLLISION_FEEDER_UPPER, strafeMeters, slow))
            .unless(
                () ->
                    RobotState.getInstance().getElevatorHeightMeters()
                        > Elevator.NO_COLLISION_FEEDER),
        Commands.deadline(
                elevator.stateUntilPosition(() -> Elevator.NO_COLLISION_MICKY),
                setArmAndStrafeStateAvoidingCollision(
                    strafe, arm, Arm.ARM_COLLISION_MICKY, strafeMeters, slow))
            .unless(
                () ->
                    (RobotState.getInstance().getElevatorHeightMeters()
                        > Elevator.NO_COLLISION_MICKY)),
        Commands.parallel(
            elevator.setElevatorState(() -> targetElevMeters),
            setArmAndStrafeStateAvoidingCollision(strafe, arm, armRads, strafeMeters, slow)));
  }

  // /**
  //  * ARM IS CURRENTLY BELOW THE COLLISION POINT AND WANTS TO MOVE UP ABOVE THE COLLISION POINT.
  //  *
  //  * <p>ELEVATOR MOVES UP UNTIL IT'S CLEAR OF THE COLLISION POINT, THEN WE MOVE THE ARM AND
  // ELEVATOR
  //  * IN PARALLEL TO THE ANTI-COLLISION POINT.
  //  *
  //  * <p>THE FINAL MOVEMENT WAITS TILL ARM IS PAST THE ANTICOLLISION THRESHOLD BEFORE MOVING.
  //  *
  //  * @param elevator
  //  * @param strafe
  //  * @param arm
  //  * @param position
  //  * @param elevMeters
  //  * @param slow
  //  * @return
  //  */
  // public static Command moveAllNoCollisionArmTooLowMicky(
  //     Elevator elevator,
  //     Strafe strafe,
  //     Arm arm,
  //     ArmStrafeState position, // TARGET POSITION
  //     double elevMeters,
  //     boolean slow) {
  //   double armRads = position.armAngleRad();
  //   double strafeMeters = position.strafeDistanceMeters();
  //   return elevator
  //       .stateUntilPosition(() -> Elevator.NO_COLLISION_MICKY)
  //       .unless(
  //           () -> RobotState.getInstance().getElevatorHeightMeters() >
  // Elevator.NO_COLLISION_MICKY)
  //       .andThen(
  //           new ParallelCommandGroup(
  //               Commands.waitUntil(
  //                       () ->
  //                           RobotState.getInstance().getArmAngleRads()
  //                               >= Arm.ARM_COLLISION_FEEDER_UPPER)
  //                   .andThen(elevator.setElevatorState(() -> elevMeters)),
  //               setArmAndStrafeStateAvoidingCollision(strafe, arm, armRads, strafeMeters,
  // slow)));
  // }

  // /**
  //  * THIS CASE OCCURS WHEN THE ARM IS CURRENTLY ABOVE THE COLLISION POINT AND WANTS TO MOVE INTO
  // THE
  //  * COLLISION POINT
  //  *
  //  * <p>HERE, WE'LL MOVE ELEVATOR TO A NON COLLIDING STATE IN PARALLEL WITH MOVING THE ARM TO THE
  //  * THRESHOLD OF THE NON-COLLIDING STATE.
  //  *
  //  * <p>THEN WE'LL, MOVE THE ARM AND ELEVATOR TO THEIR FINAL DESIRED STATES.
  //  *
  //  * <p>THIS MEANS IF THE ARM AND ELEVATOR FINAL DESIRED STATES IS A COLLISION(E.G ARM IS
  // SMASHING
  //  * INTO MICKY AND FEEDER, it WILL crush the arm) This case is handled in the collisionCase
  // method
  //  * above, instead throwing the request as COMMANDS.NONE() + a warning alert.
  //  *
  //  * @param elevator
  //  * @param strafe
  //  * @param arm
  //  * @param position
  //  * @param elevMeters
  //  * @param slow
  //  * @return
  //  */
  // public static Command moveAllNoCollisionArmSetpointTooLowMicky(
  //     Elevator elevator,
  //     Strafe strafe,
  //     Arm arm,
  //     ArmStrafeState position,
  //     double elevMeters,
  //     boolean slow) {
  //   double armRads = position.armAngleRad();
  //   double strafeMeters = position.strafeDistanceMeters();
  //   return Commands.deadline(
  //           elevator.stateUntilPosition(() -> Elevator.NO_COLLISION_MICKY),
  //           setArmAndStrafeStateAvoidingCollision(
  //               strafe, arm, Arm.ARM_COLLISION_FEEDER_UPPER, strafeMeters, slow))
  //       .unless(
  //           () -> RobotState.getInstance().getElevatorHeightMeters() >
  // Elevator.NO_COLLISION_MICKY)
  //       .andThen(
  //           setArmAndStrafeStateAvoidingCollision(strafe, arm, armRads, strafeMeters, slow)
  //               .alongWith(elevator.setElevatorState(() -> elevMeters)));
  // }

  // Converts the scoring position supplier to positions
  public static Command moveAllWithoutCollisionPrep(
      Elevator elevator,
      Strafe strafe,
      Arm arm,
      Supplier<ScoringPosition> position,
      boolean slow,
      Supplier<BranchSelection> branch) {
    return Commands.defer(
        () -> {
          ArmStrafeState armState = scoringPositionToPrep(position);
          ArmStrafeState newStrafePos =
              new ArmStrafeState(armState.armAngleRad(), strafe.strafeAlignGoal(branch));
          double elevMeters = elevator.scorePositionToPrepMeters(position.get());
          return moveAllWithoutCollision(elevator, strafe, arm, newStrafePos, elevMeters, slow);
        },
        Set.of(elevator, strafe, arm));
  }
}

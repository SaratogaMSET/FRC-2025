package frc.robot.commands.Coral;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.RobotState;
import frc.robot.RobotState.ArmStrafeState;
import frc.robot.SuperStructure.ScoringPosition;
import frc.robot.commands.SuperStructure.FollowCommand;
import frc.robot.subsystems.Coral.Arm.Arm;
import frc.robot.subsystems.Coral.Strafe.Strafe;
import frc.robot.subsystems.Elevator.Elevator;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class CoralCommands {

  public static class CoralPositions {
    public static final ArmStrafeState IDLE = new ArmStrafeState(Arm.IDLE, Strafe.IDLE);
    public static final ArmStrafeState TRANSFER = new ArmStrafeState(Arm.TRANSFER, Strafe.TRANSFER);
    public static final ArmStrafeState PREPL4 = new ArmStrafeState(Arm.PREPL4, Strafe.PREPL4);
    public static final ArmStrafeState PREPL3 = new ArmStrafeState(Arm.PREPL3, Strafe.PREPL3);
    public static final ArmStrafeState PREPL2 = new ArmStrafeState(Arm.PREPL2, Strafe.PREPL2);

    /* DO NOT RUN TS */
    public static final ArmStrafeState SCOREL4 = new ArmStrafeState(Arm.SCOREL4, 0);
    public static final ArmStrafeState SCOREL3 = new ArmStrafeState(Arm.SCOREL3, 0);
    public static final ArmStrafeState SCOREL2 = new ArmStrafeState(Arm.SCOREL2, 0);
  }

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

  public static Command setPrepArmState(
      Arm arm, Strafe strafe, Supplier<ScoringPosition> state, boolean slow) {
    return Commands.defer(
        () -> {
          if (state.get() == ScoringPosition.L2)
            return CoralCommands.setArmAndStrafeStateAvoidingCollision(
                strafe,
                arm,
                CoralPositions.PREPL2.armAngleRad(),
                CoralPositions.PREPL2.strafeDistanceMeters(),
                slow);
          // return arm.setStateNaive(CoralPositions.PREPL2.armAngleRad(), slow);
          if (state.get() == ScoringPosition.L3)
            return CoralCommands.setArmAndStrafeStateAvoidingCollision(
                strafe,
                arm,
                CoralPositions.PREPL3.armAngleRad(),
                CoralPositions.PREPL3.strafeDistanceMeters(),
                slow);
          // return arm.setStateNaive(CoralPositions.PREPL3.armAngleRad(), slow);
          if (state.get() == ScoringPosition.L4)
            return CoralCommands.setArmAndStrafeStateAvoidingCollision(
                strafe,
                arm,
                CoralPositions.PREPL4.armAngleRad(),
                CoralPositions.PREPL4.strafeDistanceMeters(),
                slow);
          // return arm.setStateNaive(CoralPositions.PREPL4.armAngleRad(), slow);
          return new InstantCommand();
        },
        Set.of(arm, strafe));
  }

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
  public static boolean atPrepPosition(Strafe strafe, Arm arm, ScoringPosition state) {
    if (state == ScoringPosition.L2)
      return arm.atPosition(CoralPositions.PREPL2) && strafe.atPosition(CoralPositions.PREPL2);
    if (state == ScoringPosition.L3)
      return arm.atPosition(CoralPositions.PREPL3) && strafe.atPosition(CoralPositions.PREPL3);
    if (state == ScoringPosition.L4)
      return arm.atPosition(CoralPositions.PREPL4) && strafe.atPosition(CoralPositions.PREPL4);
    return false;
  }

  public static boolean atScorePosition(Arm arm, ScoringPosition state) {
    if (state == ScoringPosition.L2) return arm.atPosition(CoralPositions.SCOREL2);
    if (state == ScoringPosition.L3) return arm.atPosition(CoralPositions.SCOREL3);
    if (state == ScoringPosition.L4) return arm.atPosition(CoralPositions.SCOREL4);
    return false;
  }

  public static boolean atIntermediatePosition(Arm arm, ScoringPosition state) {
    if (state == ScoringPosition.L2) return arm.atPosition(Arm.INTERMEDIATE_SCOREL2);
    if (state == ScoringPosition.L3) return arm.atPosition(Arm.INTERMEDIATE_SCOREL3);
    if (state == ScoringPosition.L4) return arm.atPosition(Arm.INTERMEDIATE_SCOREL4);
    return false;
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
                return arm.setStateNaive(() -> Arm.INTERMEDIATE_SCOREL2, slow);
              if (state.get() == ScoringPosition.L3)
                return arm.setStateNaive(() -> Arm.INTERMEDIATE_SCOREL3, slow);
              if (state.get() == ScoringPosition.L4)
                return arm.setStateNaive(() -> Arm.INTERMEDIATE_SCOREL4, slow);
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

  public static Command moveElevAndArmUntilPosition(
      Elevator elevator, Arm arm, Supplier<Double> meters, DoubleSupplier armAngle, boolean slow) {
    return elevator
        .setStateUntilSetpoint(meters)
        .alongWith(arm.moveNaiveUntilSetpoint(armAngle, slow));
  }
}

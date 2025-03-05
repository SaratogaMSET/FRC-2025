package frc.robot.subsystems.Arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.SuperStructure.ScoringPosition;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {
  private static final String TAG = "Arm";

  public record ArmState(double armAngleRad, double strafeDistanceMeters) {}

  /** Definition of Claw is Here Now */
  public static enum ClawState {
    OPEN(true),
    CLOSED(false);

    private final boolean value;

    ClawState(boolean value) {
      this.value = value;
    }

    public boolean getValue() {
      return value;
    }

    public static ClawState fromBoolean(boolean value) {
      for (ClawState status : ClawState.values()) {
        if (status.getValue() == value) {
          return status;
        }
      }

      throw new IllegalArgumentException("Claw States Don't Have a True and False" + value);
    }
  }

  private final ArmIO armIO;
  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();
  private ArmVisualizer visualizer;
  private ArmVisualizer armSetpointVisualizer;

  public static final ArmState IDLE = new ArmState(CoralArmConstants.MIN_ANGLE, 0);
  public static final ArmState TRANSFER = new ArmState(CoralArmConstants.MIN_ANGLE, 0);
  public static final ArmState PREPL4 =
      new ArmState(Units.degreesToRadians(120), CoralStrafeConstants.MAX_HEIGHT); // TODO change
  public static final ArmState PREPL3 =
      new ArmState(Units.degreesToRadians(120), CoralStrafeConstants.MAX_HEIGHT);
  public static final ArmState PREPL2 =
      new ArmState(Units.degreesToRadians(120), CoralStrafeConstants.MAX_HEIGHT);

  public static final ArmState SCOREL4 =
      new ArmState(CoralArmConstants.MAX_ANGLE, CoralStrafeConstants.MAX_HEIGHT); // TODO change
  public static final ArmState SCOREL3 =
      new ArmState(CoralArmConstants.MAX_ANGLE, CoralStrafeConstants.MAX_HEIGHT);
  public static final ArmState SCOREL2 =
      new ArmState(CoralArmConstants.MAX_ANGLE, CoralStrafeConstants.MAX_HEIGHT);

  private static final LoggedTunableNumber ARM_KP_SIM =
      new LoggedTunableNumber(TAG + "/armKP", CoralArmConstants.Sim.kP);
  private static final LoggedTunableNumber ARM_KD_SIM =
      new LoggedTunableNumber(TAG + "/armKD", CoralArmConstants.Sim.kD);
  private static final LoggedTunableNumber ARM_KG_SIM =
      new LoggedTunableNumber(TAG + "/armKG", CoralArmConstants.Sim.kG);
  private static final LoggedTunableNumber ARM_KV_SIM =
      new LoggedTunableNumber(TAG + "/armKV", CoralArmConstants.Sim.kV);
  private static final LoggedTunableNumber STRAFE_KP_SIM =
      new LoggedTunableNumber(TAG + "Strafe/strafeKP", CoralStrafeConstants.Sim.kP);
  private static final LoggedTunableNumber STRAFE_KD_SIM =
      new LoggedTunableNumber(TAG + "Strafe/strafeKD", CoralStrafeConstants.Sim.kD);
  private static final LoggedTunableNumber STRAFE_KV_SIM =
      new LoggedTunableNumber(TAG + "Strafe/strafeKV", CoralStrafeConstants.Sim.kV);

  private ProfiledPIDController armPID;
  private ArmFeedforward armFF;

  private ProfiledPIDController strafePID;
  private ElevatorFeedforward strafeFF;

  private double armGoalAngleRadians = 0;
  private double strafeGoalDistanceMeters = 0;

  public Arm(ArmIO armIO) {
    this.armIO = armIO;

    armPID =
        new ProfiledPIDController(
            ARM_KP_SIM.get(),
            0,
            ARM_KD_SIM.get(),
            new TrapezoidProfile.Constraints(
                3 * Math.PI / CoralArmConstants.TIME_TO_GOAL,
                6 * Math.PI / (CoralArmConstants.TIME_TO_GOAL * CoralArmConstants.TIME_TO_GOAL)));

    armFF = new ArmFeedforward(0, ARM_KG_SIM.get(), ARM_KV_SIM.get());

    strafePID =
        new ProfiledPIDController(
            STRAFE_KP_SIM.get(),
            0,
            STRAFE_KD_SIM.get(),
            new TrapezoidProfile.Constraints(1.5739618, 22.19198));
    strafeFF = new ElevatorFeedforward(0, 0, STRAFE_KV_SIM.get());

    visualizer = new ArmVisualizer("ArmReal", null);
    armSetpointVisualizer = new ArmVisualizer("ArmSetpoint", new Color8Bit(Color.kBlueViolet));
  }

  @Override
  public void periodic() {
    armIO.updateInputs(armInputs);
    Logger.processInputs("Coral Arm", armInputs);

    visualizer.update(getStrafePosMeters(), getArmPosRads());
    RobotState.getInstance().setStrafePosMeters(getStrafePosMeters());
    RobotState.getInstance().setArmAngleRads(getArmPosRads());
    RobotState.getInstance().setCoralState(!getClawState().getValue());

    updateControllers();

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/ArmCommand", this.getCurrentCommand().getName());
  }

  /* Not usable in Real */
  private void updateControllers() {
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () -> armPID.setPID(ARM_KP_SIM.get(), strafeGoalDistanceMeters, ARM_KD_SIM.get()),
        ARM_KP_SIM,
        ARM_KD_SIM);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () -> armFF = new ArmFeedforward(0, ARM_KG_SIM.get(), ARM_KV_SIM.get()),
        ARM_KG_SIM,
        ARM_KV_SIM);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () -> strafePID.setPID(STRAFE_KP_SIM.get(), 0, STRAFE_KD_SIM.get()),
        STRAFE_KP_SIM,
        STRAFE_KD_SIM);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () -> strafeFF = new ElevatorFeedforward(0, 0, STRAFE_KD_SIM.get()),
        STRAFE_KD_SIM);
  }

  public void armClampedPID(double armAngle) {
    MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);

    if (Robot.isReal()) {
      armIO.setMotionMagicVoltageArm(armAngle);
    } else {
      armPID(armAngle);
    }

    Logger.recordOutput("Arm/Arm Setpoint Radians", armAngle);
  }

  public void strafeClampedPID(double strafeDistance) {
    MathUtil.clamp(
        strafeDistance, CoralStrafeConstants.MIN_HEIGHT, CoralStrafeConstants.MAX_HEIGHT);

    if (Robot.isReal()) {
      armIO.setMotionMagicVoltageStrafe(strafeDistance);
    } else {
      strafePID(strafeDistance);
    }

    Logger.recordOutput("Arm/Strafe Setpoint Meters", strafeDistance);
  }

  /**
   * This should always be run instead of setArmPID
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   */
  public void armAndStrafeClampedPID(double armAngle, double strafeDistance) {
    armClampedPID(armAngle);
    strafeClampedPID(strafeDistance);
  }

  /**
   * This runs unclamped. NOT SAFE.
   *
   * <p>Simulation Only
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   */
  private void armAndStrafePID(double armAngle, double strafeDistance) {
    armPID(armAngle);
    strafePID(strafeDistance);
  }

  /**
   * Unclamped
   *
   * @param armAngle radians
   */
  private void armPID(double armAngle) {
    armSetpointVisualizer.update(strafePID.getSetpoint().position, armPID.getSetpoint().position);

    armIO.setArmVoltage(
        armPID.calculate(armInputs.armRad, armAngle)
            + armFF.calculate(armPID.getSetpoint().position, armPID.getSetpoint().velocity));
  }

  /**
   * Unclamped
   *
   * @param strafeDistance meters
   */
  private void strafePID(double strafeDistance) {
    armSetpointVisualizer.update(strafePID.getSetpoint().position, armPID.getSetpoint().position);

    armIO.setStrafeVoltage(
        strafePID.calculate(armInputs.strafeMeters, strafeDistance)
            + strafeFF.calculate(
                strafePID.getSetpoint().position, strafePID.getSetpoint().velocity));
  }

  public double getArmPosRads() {
    return armInputs.armRad;
  }

  public double getStrafePosMeters() {
    return armInputs.strafeMeters;
  }

  /**
   * True = open, False = close
   *
   * @param claw
   */
  public void setClawState(ClawState claw) {
    armIO.setClaw(claw.getValue());
  }

  public ClawState getClawState() {
    return ClawState.fromBoolean(armInputs.claw);
  }

  public void setArmVoltage(double voltage) {
    armIO.setArmVoltage(voltage);
  }

  public void setStrafeVoltage(double voltage) {
    armIO.setStrafeVoltage(voltage);
  }

  public Command openClaw() {
    return this.run(() -> setClawState(ClawState.OPEN)).withName("Claw Open Command");
  }

  public Command closeClaw() {
    return this.run(() -> setClawState(ClawState.CLOSED)).withName("Claw Close Command");
  }

  public Command setPrepArmState(Supplier<ScoringPosition> state) {
    return Commands.defer(
        () -> {
          if (state.get() == ScoringPosition.L2) return setArmStateAvoidingCollision(PREPL2);
          if (state.get() == ScoringPosition.L3) return setArmStateAvoidingCollision(PREPL3);
          if (state.get() == ScoringPosition.L4) return setArmStateAvoidingCollision(PREPL4);
          return new InstantCommand();
        },
        Set.of(this));
  }

  /** THESE STATES MUST NEVER CAUSE A COLLISION. */
  public Command setScoreArmState(Supplier<ScoringPosition> state) {
    return Commands.defer(
        () -> {
          if (state.get() == ScoringPosition.L2) return setArmStateNaive(SCOREL2, ClawState.OPEN);
          if (state.get() == ScoringPosition.L3) return setArmStateNaive(SCOREL3, ClawState.OPEN);
          if (state.get() == ScoringPosition.L4) return setArmStateNaive(SCOREL4, ClawState.OPEN);
          return new InstantCommand();
        },
        Set.of(this));
  }
  /**
   * @param state
   * @return
   */
  public boolean atPrepPosition(ScoringPosition state) {
    if (state == ScoringPosition.L2) return atPosition(PREPL2);
    if (state == ScoringPosition.L3) return atPosition(PREPL3);
    if (state == ScoringPosition.L4) return atPosition(PREPL4);
    return false;
  }

  public boolean atScorePosition(ScoringPosition state) {
    if (state == ScoringPosition.L2) return atPosition(SCOREL2);
    if (state == ScoringPosition.L3) return atPosition(SCOREL3);
    if (state == ScoringPosition.L4) return atPosition(SCOREL4);
    return false;
  }

  /**
   * THIS SHOULD BE THE ONLY BOUNDS CHECKING CODE RUN FROM THIS SUBSYSTEM. IT HAS TUNED UNITS
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   * @return True if the subsystem is currently at the passed in goal position. False if not.
   */
  public boolean atPosition(double armAngle, double strafeDistance) {
    armAngle = MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);
    strafeDistance =
        MathUtil.clamp(
            strafeDistance, CoralStrafeConstants.MIN_HEIGHT, CoralStrafeConstants.MAX_HEIGHT);

    boolean armAtGoal =
        EqualsUtil.epsilonEquals(getArmPosRads(), armAngle, Units.degreesToRadians(3));
    boolean strafeAtGoal =
        EqualsUtil.epsilonEquals(getStrafePosMeters(), strafeDistance, Units.inchesToMeters(3));

    Logger.recordOutput("Arm/armAtGoal?", armAtGoal);
    Logger.recordOutput("Arm/lateratorAtGoal?", strafeAtGoal);
    return armAtGoal && strafeAtGoal;
  }

  public boolean atPosition(ArmState state) {
    return atPosition(state.armAngleRad, state.strafeDistanceMeters);
  }

  public Command setArmStateAvoidingCollision(ArmState state) {
    return setArmStateAvoidingCollision(state.armAngleRad, state.strafeDistanceMeters);
  }

  public Command setArmStateNaive(ArmState state) {
    return setArmStateNaive(state.armAngleRad, state.strafeDistanceMeters);
  }

  /**
   * Assumes no collision will occur. DO NOT RUN THIS UNLESS YOU'RE SURE THERES NO COLLISION
   *
   * <p>Implement this to deprecate forever:
   * https://www.chiefdelphi.com/t/controlling-a-wrist-on-an-elevator-while-avoiding-collisions/483756/36
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   * @return Command Factory
   */
  public Command setArmStateNaive(double armAngle, double strafeDistance) {
    return this.run(() -> armAndStrafeClampedPID(armAngle, strafeDistance))
        .withName("Naive Arm Set State");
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
  public Command setArmStateNaive(double armAngle, double strafeDistance, ClawState claw) {
    return setArmStateNaive(armAngle, strafeDistance)
        .until(() -> atPosition(armAngle, strafeDistance))
        .andThen(this.runOnce(() -> setClawState(claw)))
        .andThen(setArmStateNaive(armAngle, strafeDistance));
    // Holds in place after depositing claw
  }

  public Command setArmStateNaive(ArmState armState, ClawState claw) {
    return setArmStateNaive(armState.armAngleRad, armState.strafeDistanceMeters, claw);

    // Holds in place after depositing claw
  }

  /**
   * SHOULD BE CALLED 99% OF TIME FOR EVERY ARM MOVEMENT WHERE WE ARE CONFIDENT THAT THE ARM CAN
   * MOVE WITHOUT COLLIDING INTO THE ALGAE SHOOTER.
   *
   * <p>Moves Laterator to 0 before moving the Arm
   *
   * @param armAngle Radians
   * @param strafeDistance Meters
   * @return Command Factory
   */
  public Command setArmStateAvoidingCollision(double armAngle, double strafeDistance) {
    return this.run(() -> armAndStrafeClampedPID(getArmPosRads(), 0)) // Laterator zero
        .until(() -> atPosition(getArmPosRads(), 0)) // Bring in(laterator zero)
        .andThen(this.run(() -> armAndStrafeClampedPID(armAngle, 0))) // Arm to Goal
        .until(() -> atPosition(armAngle, 0)) // Arm at Goal
        .andThen(
            this.run(
                () ->
                    armAndStrafeClampedPID(
                        armAngle, strafeDistance))) // Move Latertor to goal. Runs indefinetly
        .withName("Collision Check Arm Set State");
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
   * @param claw True = open, False = close
   * @return Command Factory
   */
  public Command setArmStateAvoidingCollision(
      double armAngle, double strafeDistance, ClawState claw) {
    return setArmStateAvoidingCollision(armAngle, strafeDistance)
        .until(() -> atPosition(armAngle, strafeDistance))
        .andThen(this.runOnce(() -> setClawState(claw)))
        .andThen(setArmStateNaive(armAngle, strafeDistance));
  }

  public Command homeStrafe() {
    return this.run(() -> armIO.setStrafeVoltage(-1.0))
        .until(() -> armInputs.strafeTorqueCurrent < -20.0)
        .finallyDo(
            (interrupted) -> {
              armIO.setStrafeVoltage(0.0);
              if (!interrupted) armIO.resetStrafeEncoder();
            });
  }

  public void stopArm() {
    armIO.stopArm();
  }

  public void resetStrafeEncoder() {
    armIO.resetStrafeEncoder();
  }

  /**
   * @param enabled True = brake, False = coast
   */
  public void setBrakeModeArm(boolean enabled) {
    armIO.setBrakeModeArm(enabled);
  }

  public void stopStrafe() {
    armIO.stopStrafe();
  }

  /**
   * @param enabled True = brake, False = coast
   */
  public void setBrakeModeStrafe(boolean enabled) {
    armIO.setBrakeModeStrafe(enabled);
  }

  public boolean didStrafeHitReef() {
    return armInputs.strafeTorqueCurrent > 20.0;
  }

  public Command alignStrafeWithReef() {
    return this.run(() -> armIO.setStrafeVoltage(1.0))
        .until(
            () ->
                didStrafeHitReef()
                    || armInputs.strafeMeters
                        >= (CoralStrafeConstants.MAX_HEIGHT)) // TODO: make this not with 0.1 offset
        .finallyDo((interrupted) -> armIO.setStrafeVoltage(0.0))
        .withName("Align Strafe with Reef");
  }
}

package frc.robot.subsystems.Coral.Arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.RobotState.ArmStrafeState;
import frc.robot.subsystems.Coral.ArmVisualizer;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {
  private static final String TAG = "Arm";

  /** Definition of Claw is Here Now */
  // public static enum ClawState {
  //   OPEN(true),
  //   CLOSED(false);

  //   private final boolean value;

  //   ClawState(boolean value) {
  //     this.value = value;
  //   }

  //   public boolean getValue() {
  //     return value;
  //   }

  //   public static ClawState fromBoolean(boolean value) {
  //     for (ClawState status : ClawState.values()) {
  //       if (status.getValue() == value) {
  //         return status;
  //       }
  //     }

  //     throw new IllegalArgumentException("Claw States Don't Have a True and False" + value);
  //   }
  // }

  private final ArmIO armIO;

  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();
  private ArmVisualizer visualizer;
  private ArmVisualizer armSetpointVisualizer;

  public static final double IDLE = Units.degreesToRadians(90);
  public static final double TRANSFER = -1.254;
  public static final double HAND_OFF_CLAW = -1.371378;

  public static final double PREPL4 = 1.1658254; // TODO
  public static final double PREPL3 = 1.4879614;
  public static final double PREPL2 = -1.3928546;

  public static final double INTERMEDIATE_SCOREL4 = 1.6812429 + Units.degreesToRadians(10);
  public static final double INTERMEDIATE_SCOREL3 = 1.8377090;
  public static final double INTERMEDIATE_SCOREL2 = -1.889864;

  public static final double SCOREL4 = IDLE; //
  public static final double SCOREL3 = INTERMEDIATE_SCOREL3;
  public static final double SCOREL2 = -1.6168158;

  private static final LoggedTunableNumber ARM_KP_SIM =
      new LoggedTunableNumber(TAG + "/armKP", CoralArmConstants.Sim.kP);
  private static final LoggedTunableNumber ARM_KD_SIM =
      new LoggedTunableNumber(TAG + "/armKD", CoralArmConstants.Sim.kD);
  private static final LoggedTunableNumber ARM_KG_SIM =
      new LoggedTunableNumber(TAG + "/armKG", CoralArmConstants.Sim.kG);
  private static final LoggedTunableNumber ARM_KV_SIM =
      new LoggedTunableNumber(TAG + "/armKV", CoralArmConstants.Sim.kV);

  private ProfiledPIDController armPID;
  private ArmFeedforward armFF;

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

    visualizer = new ArmVisualizer("Arm", null);
    armSetpointVisualizer = new ArmVisualizer("ArmSetpoints", new Color8Bit(Color.kBlueViolet));
  }

  @Override
  public void periodic() {
    armIO.updateInputs(armInputs);
    Logger.processInputs("Coral Arm", armInputs);

    RobotState.getInstance().setArmAngleRads(getPosRads());
    // RobotState.getInstance().setCoralState(!getClawState().getValue());

    visualizer.update(getPosRads());

    updateControllers();

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/ArmCommand", this.getCurrentCommand().getName());
  }

  /* Not usable in Real */
  private void updateControllers() {
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () -> armPID.setPID(ARM_KP_SIM.get(), 0, ARM_KD_SIM.get()),
        ARM_KP_SIM,
        ARM_KD_SIM);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () -> armFF = new ArmFeedforward(0, ARM_KG_SIM.get(), ARM_KV_SIM.get()),
        ARM_KG_SIM,
        ARM_KV_SIM);
  }

  public void clampedPID(double armAngle) {
    MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);

    if (Robot.isReal()) {
      armIO.setMotionMagicVoltage(armAngle);
    } else {
      armPIDF(armAngle);
    }

    Logger.recordOutput("Arm/Arm Setpoint Radians", armAngle);
  }

  public void clampedPID(double armAngle, boolean slow) {
    MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);

    if (Robot.isReal()) {
      if (slow) {
        armIO.setMotionMagicVoltageSlow(armAngle);
      } else {
        armIO.setMotionMagicVoltage(armAngle);
      }
    } else {
      armPIDF(armAngle);
    }

    Logger.recordOutput("Arm/Arm Setpoint Radians", armAngle);
  }

  /**
   * Unclamped
   *
   * @param armAngle radians
   */
  private void armPIDF(double armAngle) {
    armSetpointVisualizer.update(armPID.getSetpoint().position);

    armIO.setVoltage(
        armPID.calculate(armInputs.armRad, armAngle)
            + armFF.calculate(armPID.getSetpoint().position, armPID.getSetpoint().velocity));
  }

  public double getPosRads() {
    return armInputs.armRad;
  }

  /**
   * True = open, False = close
   *
   * @param claw
   */
  // public void setClawState(ClawState claw) {
  //   armIO.setClaw(claw.getValue());
  // }

  // public ClawState getClawState() {
  //   return ClawState.fromBoolean(armInputs.claw);
  // }

  public void setVoltage(double voltage) {
    armIO.setVoltage(voltage);
  }

  public Command setVoltageState(double voltage) {
    return this.run(() -> setVoltage(voltage));
  }

  // public Command openClaw() {
  //   return this.run(() -> setClawState(ClawState.OPEN)).withName("Claw Open Command");
  // }

  // public Command closeClaw() {
  //   return this.run(() -> setClawState(ClawState.CLOSED)).withName("Claw Close Command");
  // }

  /**
   * THIS SHOULD BE THE ONLY BOUNDS CHECKING CODE RUN FROM THIS SUBSYSTEM. IT HAS TUNED UNITS
   *
   * @param armAngle Radians
   * @return True if the subsystem is currently at the passed in goal position. False if not.
   */
  public boolean atPosition(double armAngle) {
    armAngle = MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);

    boolean armAtGoal = EqualsUtil.epsilonEquals(getPosRads(), armAngle, Units.degreesToRadians(3));
    Logger.recordOutput("Arm/armAtGoal?", armAtGoal);
    return armAtGoal;
  }

  public boolean atPosition(ArmStrafeState state) {
    return atPosition(state.armAngleRad());
  }

  public Command setStateNaive(ArmStrafeState state) {
    return setStateNaive(state.armAngleRad());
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
  public Command setStateNaive(double armAngle) {
    return this.run(() -> clampedPID(armAngle))
        .until(() -> Math.abs(armInputs.armTorqueCurrent) > 50)
        .withName("Naive Arm Set State");
  }

  public Command setStateNaive(double armAngle, boolean slow) {
    return this.run(() -> clampedPID(armAngle, slow))
        .until(() -> Math.abs(armInputs.armTorqueCurrent) > 50)
        .withName("Slow Naive Arm Set State");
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
  // public Command setArmStateNaive(double armAngle, double strafeDistance, ClawState claw) {
  //   return setArmStateNaive(armAngle, strafeDistance)
  //       .until(() -> atPosition(armAngle, strafeDistance))
  //       .andThen(this.runOnce(() -> setClawState(claw)))
  //       .andThen(setArmStateNaive(armAngle, strafeDistance));
  //   // Holds in place after depositing claw
  // }

  // public Command setStateNaive(ArmState armState) {
  //   return setArmStateNaive(armState.armAngleRad);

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
  // public Command setArmStateAvoidingCollision(
  //     double armAngle, double strafeDistance, ClawState claw) {
  //   return setArmStateAvoidingCollision(armAngle, strafeDistance)
  //       .until(() -> atPosition(armAngle, strafeDistance))
  //       .andThen(this.runOnce(() -> setClawState(claw)))
  //       .andThen(setArmStateNaive(armAngle, strafeDistance));
  // }

  public void stopArm() {
    armIO.stop();
  }

  public void setBrakeMode(boolean enabled) {
    armIO.setBrakeMode(enabled);
  }
}

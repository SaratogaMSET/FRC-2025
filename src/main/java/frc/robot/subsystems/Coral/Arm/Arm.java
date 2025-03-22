package frc.robot.subsystems.Coral.Arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.RobotState.ArmStrafeState;
import frc.robot.subsystems.Coral.ArmVisualizer;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.Set;
import java.util.function.DoubleSupplier;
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

  public static double armSetpointGoal;
  public boolean atGoal;

  public static final double IDLE = Units.degreesToRadians(90);
  public static final double TRANSFER = -1.264565;
  public static final double HAND_OFF_CLAW = -1.371378;
  public static final double INTAKE_CLAW_GRAB = -1.043;
  public static final double SLAM_CORAL = -1.2517 - Units.degreesToRadians(8);
  // HAND_OFF_CLAW; // -1.359107 - Units.degreesToRadians(6);

  public static final double PREPL4 = 1.3222914; // TODO
  public static final double PREPL3 = 1.3713788;
  public static final double PREPL2 = -1.5723303;

  public static final double INTERMEDIATE_SCOREL4 = 1.96;
  public static final double INTERMEDIATE_SCOREL3 = 1.93588375;
  public static final double INTERMEDIATE_SCOREL2 = -1.98190318;

  public static final double AVOIDING_REEF = PREPL4;

  public static final double SCOREL4 = IDLE;
  public static final double SCOREL3 = 1.972699;
  public static final double SCOREL2 = -1.9558255;

  public static final double ARM_COLLISION = -0.34;

  private static final LoggedTunableNumber ARM_KP_SIM =
      new LoggedTunableNumber(TAG + "/armKP", CoralArmConstants.Sim.kP);
  private static final LoggedTunableNumber ARM_KD_SIM =
      new LoggedTunableNumber(TAG + "/armKD", CoralArmConstants.Sim.kD);
  private static final LoggedTunableNumber ARM_KG_SIM =
      new LoggedTunableNumber(TAG + "/armKG", CoralArmConstants.Sim.kG);
  private static final LoggedTunableNumber ARM_KV_SIM =
      new LoggedTunableNumber(TAG + "/armKV", CoralArmConstants.Sim.kV);

  private static final LoggedTunableNumber ARM_SETPOINT_RAD =
      new LoggedTunableNumber("Arm/Arm Arbitary Setpoint (Radians)", 0.0);

  private static final LoggedTunableNumber ARM_VOLTAGE =
      new LoggedTunableNumber("Arm/Arm Arbitary Voltage", 0.1);

  private ProfiledPIDController armPID;
  private ArmFeedforward armFF;

  private final Alert motorDisconnectedAlert;
  private final Alert encoderDisconnectedAlert;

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
    motorDisconnectedAlert = new Alert("Disconnected motor on arm.", Alert.AlertType.kError);
    encoderDisconnectedAlert = new Alert("Disconnected encoder on arm.", Alert.AlertType.kError);
  }

  @Override
  public void periodic() {
    armIO.updateInputs(armInputs);
    Logger.processInputs("Coral Arm", armInputs);

    RobotState.getInstance().setArmAngleRads(getPosRads());
    RobotState.getInstance().setArmSetpointRadians(armSetpointGoal);
    // RobotState.getInstance().setCoralState(!getClawState().getValue());

    visualizer.update(getPosRads());

    updateControllers();

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/ArmCommand", this.getCurrentCommand().getName());

    motorDisconnectedAlert.set(!armInputs.motorConnected);
    encoderDisconnectedAlert.set(!armInputs.encoderConnected);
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
    clampedPID(armAngle, false);
  }

  public void clampedPID(double armAngle, boolean slow) {
    MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE); // TODO

    if (Robot.isReal()) {
      if (slow) {
        armIO.setMotionMagicVoltageSlow(armAngle);
      } else {
        armIO.setMotionMagicVoltage(armAngle);
      }
    } else {
      armPIDF(armAngle);
    }

    atGoal = atPosition(armAngle);

    Logger.recordOutput("SubsystemGoals/Arm Setpoint Radians", armAngle);

    armSetpointGoal = armAngle;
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
    Logger.recordOutput("SubsystemGoals/ARmAtGoal?", armAtGoal);
    return armAtGoal;
  }

  public boolean atPosition(double armAngle, double degreeEpsilon) {
    armAngle = MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);

    boolean armAtGoal =
        EqualsUtil.epsilonEquals(getPosRads(), armAngle, Units.degreesToRadians(degreeEpsilon));
    Logger.recordOutput("SubsystemGoals/ARmAtGoal?", armAtGoal);
    return armAtGoal;
  }

  public boolean atPosition(ArmStrafeState state) {
    return atPosition(state.armAngleRad());
  }

  public Command setStateNaive(ArmStrafeState state) {
    return setStateNaive(() -> state.armAngleRad());
  }

  /**
   * Runs PID
   *
   * @param armAngle Radians
   * @param slow true = slow
   * @return
   */
  public Command setStateNaive(DoubleSupplier armAngle) {
    return setStateNaive(armAngle, false).withName("Naive Arm Set State");
  }

  /**
   * Runs PID
   *
   * @param armAngle Radians
   * @param slow true = slow
   * @return
   */
  public Command setStateNaive(DoubleSupplier armAngle, boolean slow) {
    return this.run(() -> clampedPID(armAngle.getAsDouble(), slow))
        .until(() -> Math.abs(armInputs.armTorqueCurrent) > 50 && Robot.isReal())
        .withName("Slow Naive Arm Set State");
  }

  public Command holdPosition() {
    return this.run(() -> clampedPID(RobotState.roundToNearestThouandths(getPosRads())))
        .withName("Hold Arm Position");
  }

  public Command naiveUntilPosition(DoubleSupplier armAngle, boolean slow) {
    return setStateNaive(armAngle, slow)
        .until(() -> atPosition(armAngle.getAsDouble()))
        .withName("More Naive Arm Set State");
  }

  public Command runTestPosition() {
    return Commands.defer(() -> setStateNaive(() -> ARM_SETPOINT_RAD.get()), Set.of(this));
  }

  /** SETS TO NEUTRAL MODE */
  public void stopArm() {
    armIO.stop();
  }

  public void setBrakeMode(boolean enabled) {
    armIO.setBrakeMode(enabled);
  }

  public Command runTestVoltage() {
    return Commands.defer(() -> this.run(() -> setVoltage(ARM_VOLTAGE.get())), Set.of(this));
  }
}

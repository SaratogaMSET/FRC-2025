package frc.robot.subsystems.Coral.Arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.RobotState.ArmStrafeState;
import frc.robot.SuperStructure.ScoringPosition;
import frc.robot.commands.SuperStructure.HoldArm;
import frc.robot.subsystems.Coral.ArmVisualizer;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {
  private static final String TAG = "Arm";

  private final ArmIO armIO;

  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();
  private ArmVisualizer visualizer;
  private ArmVisualizer armSetpointVisualizer;

  public static double armSetpointGoal;
  public boolean atGoal;

  private static final double MAX_CURRENT_THRESHOLD = 100;

  public static final double IDLE = -0.5205; // Units.degreesToRadians(90);
  public static final double INTAKE = -0.8;
  public static final double TRANSFER = -1.212;
  public static final double HAND_OFF_CLAW = -1.371378 - Units.degreesToRadians(4);
  public static final double INTAKE_CLAW_GRAB = -1.043;
  public static final double SLAM_CORAL = -1.2517 - Units.degreesToRadians(8);

  public static final double PREPL4 = 1.4419419; // TODO
  public static final double PREPL3 = 1.3867186;
  public static final double PRE_INTERMEDIATE_L2 = -1.884;
  public static final double PREPL2 = -1.4695536;

  public static final double INTERMEDIATE_SCOREL4 =
      1.6659; // 1.89906821 + Units.degreesToRadians(6);
  public static final double INTERMEDIATE_SCOREL3 = 2.07 - Units.degreesToRadians(5);
  public static final double INTERMEDIATE_SCOREL2 =
      -2.2 - Units.degreesToRadians(2); // -1.935883754;

  public static final double PREP_ALGAE_REMOVAL_LOW = PREPL3;
  public static final double PREP_ALGAE_REMOVAL_HIGH = PREPL3;

  public static final double INTERMEDIATE_ALGAE_REMOVAL_LOW = CoralArmConstants.MAX_ANGLE;
  public static final double INTERMEDIATE_ALGAE_REMOVAL_HIGH = CoralArmConstants.MAX_ANGLE;

  public static final double HOME = PREPL4;

  public static final double AVOIDING_REEF = PREPL4;
  public static final double AVOIDING_CLIMB = 0;

  public static final double SCOREL4 = 1.89996 + Units.degreesToRadians(6);
  public static final double SCOREL3 = INTERMEDIATE_SCOREL3;
  public static final double SCOREL2 = INTERMEDIATE_SCOREL2; // -1.935883754;

  public static final double ARM_COLLISION_FEEDER_UPPER = -0.34;
  public static final double ARM_COLLISION_FEEDER_LOWER =
      ARM_COLLISION_FEEDER_UPPER - Units.degreesToRadians(5);
  // The threshold arm can move to just outside micky
  public static final double ARM_COLLISION_MICKY = -1.22;

  public static final double HANG = CoralArmConstants.MAX_ANGLE;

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

    visualizer.update(getPosRads());

    updateControllers();

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/ArmCommand", this.getCurrentCommand().getName());

    motorDisconnectedAlert.set(!armInputs.motorConnected);
    encoderDisconnectedAlert.set(!armInputs.encoderConnected);

    if (armInputs.armTorqueCurrent > MAX_CURRENT_THRESHOLD) {
      try (Alert armHighCurrent = new Alert("Arm Current Above Threshold", AlertType.kWarning)) {
        armHighCurrent.set(true);
      }
    }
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
  /**********check here?**/
  public void clampedPID(double armAngle, boolean slow) {
    armAngle = MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);

    if (Robot.isReal()) {
      if (slow) {
        armIO.setMotionMagicVoltageSlow(armAngle);
      } else {
        armIO.setMotionMagicVoltage(armAngle);
      }
    } else {
      armPIDF(armAngle);
    }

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

  public void setVoltage(double voltage) {
    armIO.setVoltage(voltage);
  }

  public Command setVoltageState(double voltage) {
    return this.run(() -> setVoltage(voltage));
  }

  /**
   * THIS SHOULD BE THE ONLY BOUNDS CHECKING CODE RUN FROM THIS SUBSYSTEM. IT HAS TUNED UNITS
   *
   * @param armAngle Radians
   * @return True if the subsystem is currently at the passed in goal position. False if not.
   */
  public boolean atPosition(double armAngle) {
    return atPosition(armAngle, 3);
  }

  public boolean atPosition(double armAngle, double degreeEpsilon) {
    armAngle = MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);

    boolean armAtGoal =
        EqualsUtil.epsilonEquals(getPosRads(), armAngle, Units.degreesToRadians(degreeEpsilon));
    Logger.recordOutput("SubsystemGoals/ArmAtGoal?", armAtGoal);
    return armAtGoal;
  }

  public boolean abovePosition(double armAngle) {
    return getPosRads() >= armAngle - Units.degreesToRadians(3);
  }

  public boolean belowPosition(double armAngle) {
    return getPosRads() <= armAngle;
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
        .until(() -> Math.abs(armInputs.armTorqueCurrent) > MAX_CURRENT_THRESHOLD && Robot.isReal())
        .withName("Slow Naive Arm Set State");
  }

  public Command holdPosition() {
    return new HoldArm(this);
  }

  public Command naiveUntilPosition(DoubleSupplier armAngle, boolean slow) {
    return setStateNaive(armAngle, slow)
        .until(() -> atPosition(armAngle.getAsDouble()))
        .withName("More Naive Arm Set State");
  }

  public Command naiveUntilPosition(DoubleSupplier armAngle) {
    return setStateNaive(armAngle)
        .until(() -> atPosition(armAngle.getAsDouble()))
        .withName("More Naive Arm Set State");
  }

  public Command setNaiveToPrep(Supplier<ScoringPosition> state, boolean slow) {
    return Commands.defer(
            () ->
                switch (state.get()) {
                  case L2 -> this.setStateNaive(() -> Arm.PREPL2, slow);
                  case L3 -> this.setStateNaive(() -> Arm.PREPL3, slow);
                  case L4 -> this.setStateNaive(() -> Arm.PREPL4, slow);
                  case ALGAE_REMOVAL_HIGH -> this.setStateNaive(
                      () -> Arm.PREP_ALGAE_REMOVAL_HIGH, slow);
                  case ALGAE_REMOVAL_LOW -> this.setStateNaive(
                      () -> Arm.PREP_ALGAE_REMOVAL_LOW, slow);
                  default -> new InstantCommand();
                },
            Set.of(this))
        .withName("Intermediate Score");
  }

  /** SETS TO NEUTRAL MODE */
  public void stopArm() {
    armIO.stop();
  }

  public void setBrakeMode(boolean enabled) {
    armIO.setBrakeMode(enabled);
  }
}

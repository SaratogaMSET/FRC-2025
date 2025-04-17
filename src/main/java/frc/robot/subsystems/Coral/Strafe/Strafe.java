package frc.robot.subsystems.Coral.Strafe;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.RobotState.ArmStrafeState;
import frc.robot.SuperStructure.BranchSelection;
import frc.robot.SuperStructure.ScoringPosition;
import frc.robot.subsystems.Coral.StrafeVisualizer;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Strafe extends SubsystemBase {
  private final StrafeIO io;
  private final StrafeIOInputsAutoLogged inputs = new StrafeIOInputsAutoLogged();

  // these 3 are the same
  // TODO: change
  public static final double TRANSFER = 0.014188;
  public static final double IDLE = TRANSFER;
  public static final double AVOIDING_COLLISIONS = TRANSFER;
  public static final double HANG = CoralStrafeConstants.MAX_HEIGHT;

  public static final double PREPL4 = TRANSFER;
  public static final double PREPL3 = PREPL4;
  public static final double PREPL2 = PREPL4;

  public static final double L2_VS_L4_POSITION_DRIFT = 0.02833;

  // TODO: Change
  public static final double HOME = 0;

  public static double strafeSetpoint;
  /* These should not be run this competition, only for post vision robot */
  public static final double SCOREL4 = PREPL4;
  public static final double SCOREL3 = PREPL4;
  public static final double SCOREL2 = PREPL4;

  // TODO: Change
  private static final double MAX_HEIGHT_L2 = 0.1419; // Still hits igus sometimes

  private static final LoggedTunableNumber STRAFE_KP_SIM =
      new LoggedTunableNumber("Strafe/strafeKP", CoralStrafeConstants.Sim.kP);
  private static final LoggedTunableNumber STRAFE_KD_SIM =
      new LoggedTunableNumber("Strafe/strafeKD", CoralStrafeConstants.Sim.kD);
  private static final LoggedTunableNumber STRAFE_KV_SIM =
      new LoggedTunableNumber("Strafe/strafeKV", CoralStrafeConstants.Sim.kV);

  private ProfiledPIDController strafePID;
  private ElevatorFeedforward strafeFF;

  private StrafeVisualizer strafeVisualizer;
  private StrafeVisualizer strafeSetpointVisualizer;

  private final Alert disconnectedAlert;

  public Strafe(StrafeIO io) {
    this.io = io;
    strafePID =
        new ProfiledPIDController(
            STRAFE_KP_SIM.get(),
            0,
            STRAFE_KD_SIM.get(),
            new TrapezoidProfile.Constraints(1.5739618, 22.19198));
    strafeFF = new ElevatorFeedforward(0, 0, STRAFE_KV_SIM.get());

    disconnectedAlert = new Alert("Disconnected motor on strafe.", AlertType.kError);

    strafeVisualizer = new StrafeVisualizer("Strafe", null);
    strafeSetpointVisualizer =
        new StrafeVisualizer("StrafeSetpoints", new Color8Bit(Color.kBlueViolet));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Coral Strafe", inputs);

    RobotState.getInstance().setStrafePosMeters(getPosMeters());
    strafeVisualizer.update(getPosMeters());

    updateControllers();

    disconnectedAlert.set(!inputs.connected);

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/StrafeCommand", this.getCurrentCommand().getName());

    RobotState.getInstance().setStrafeSetpointMeters(strafeSetpoint); // this stinks
    Pose2d currentPose = RobotState.getInstance().getEstimatedPose();
    Logger.recordOutput(
        "Strafe/StrafeCurrentFieldRelative",
        currentPose.transformBy(
            new Transform2d(
                RobotState.strafeMetersToRobotRelative(inputs.meters),
                0,
                new Rotation2d(Math.PI / 2))));
  }

  private void updateControllers() {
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

  public void clampedPID(double strafeDistance) {
    double strafeMax = CoralStrafeConstants.MAX_HEIGHT;
    if (RobotState.getInstance().getArmAngleRads() < 0) {
      strafeMax = MAX_HEIGHT_L2;
    }
    strafeDistance = MathUtil.clamp(strafeDistance, CoralStrafeConstants.MIN_HEIGHT, strafeMax);

    if (Robot.isReal()) {
      io.setMotionMagicVoltage(strafeDistance, 0);
    } else {
      strafePIDF(strafeDistance);
    }
    Logger.recordOutput("SubsystemGoals/Strafe Setpoint Meters", strafeDistance);

    strafeSetpoint = strafeDistance;
  }

  private void strafePIDF(double strafeDistance) {
    strafeSetpointVisualizer.update(strafePID.getSetpoint().position);

    io.setVoltage(
        strafePID.calculate(inputs.meters, strafeDistance)
            + strafeFF.calculate(
                strafePID.getSetpoint().position, strafePID.getSetpoint().velocity));
  }

  public double getPosMeters() {
    return inputs.meters;
  }

  public void setVoltage(double voltage) {
    io.setVoltage(voltage);
  }

  public boolean atPosition(double strafeDistance) {
    double strafeMax = CoralStrafeConstants.MAX_HEIGHT;
    if (RobotState.getInstance().getArmAngleRads() < 0) {
      strafeMax = MAX_HEIGHT_L2;
    }
    strafeDistance = MathUtil.clamp(strafeDistance, CoralStrafeConstants.MIN_HEIGHT, strafeMax);
    boolean strafeAtGoal = EqualsUtil.epsilonEquals(getPosMeters(), strafeDistance, 0.02);

    Logger.recordOutput("SubsystemGoals/StrafeAtGoal?", strafeAtGoal);
    return strafeAtGoal;
  }

  public boolean atPosition(ArmStrafeState state) {
    return atPosition(state.strafeDistanceMeters());
  }

  /**
   * @param enabled True = brake, False = coast
   */
  public void setBrakeMode(boolean enabled) {
    io.setBrakeMode(enabled);
  }

  public void resetEncoder() {
    io.resetEncoder();
  }

  public Command home() {
    return this.run(() -> io.setVoltage(-1.0))
        .until(() -> inputs.torqueCurrent < -30.0)
        .finallyDo(
            (interrupted) -> {
              io.setVoltage(0.0);
              if (!interrupted) {
                io.resetEncoder();
                setHomed(true);
              }
            });
  }

  public boolean didStrafeHitReef() {
    return inputs.inductionSensor || inputs.torqueCurrent > 30;
  }

  public Command setStateNaive(DoubleSupplier strafeDistance) {
    return this.run(() -> clampedPID(strafeDistance.getAsDouble()))
        .withName("Set Strafe State Naive");
  }

  public Command stopCommand() {
    return this.runOnce(() -> io.stop());
  }

  public Command holdCommand() {
    return this.run(() -> io.stop());
  }

  public boolean isRunning() {
    return !EqualsUtil.epsilonEquals(inputs.voltage, 0.0, 0.05);
  }

  public boolean isHomed() {
    return RobotState.getInstance().isStrafeHasHomed();
  }

  public void setHomed(boolean b) {
    RobotState.getInstance().setStrafeHasHomed(b);
  }

  public Command naiveUntilPosition(DoubleSupplier strafeDistance) {
    return setStateNaive(strafeDistance)
        .until(() -> atPosition(strafeDistance.getAsDouble()))
        .andThen(stopCommand());
  }

  public Command alignToBranch(Supplier<BranchSelection> branch) {
    return Commands.run(
        () -> {
          double strafeTargetRobotRelative = strafeAlignTargetRobotRelative(branch);
          Pose2d currentPose = RobotState.getInstance().getEstimatedPose();
          Logger.recordOutput(
              "Strafe/StrafeTargetFieldRelative",
              currentPose.transformBy(
                  new Transform2d(strafeTargetRobotRelative, 0, new Rotation2d(Math.PI / 2))));
          Logger.recordOutput("Strafe/StrafeSetpointBranch", strafeAlignGoal(branch));
          // RobotState.strafeMetersToRobotRelative(strafeTargetRobotRelative));
          clampedPID(
              strafeAlignGoal(
                  branch)); // RobotState.strafeMetersToRobotRelative(strafeTargetRobotRelative));
        },
        this);
  }

  public double strafeAlignGoal(Supplier<BranchSelection> branch) {
    if (RobotState.getInstance().getLockedScoringPosition() == ScoringPosition.L2)
      return RobotState.strafeMetersToRobotRelative(strafeAlignTargetRobotRelative(branch))
          + L2_VS_L4_POSITION_DRIFT;
    return RobotState.strafeMetersToRobotRelative(strafeAlignTargetRobotRelative(branch));
  }

  public double strafeAlignTargetRobotRelative(Supplier<BranchSelection> branch) {
    Pose2d targetPose =
        switch (branch.get()) {
          case LEFT -> RobotState.getInstance().getLeftBranchPose();
          case RIGHT -> RobotState.getInstance().getRightBranchPose();
          default -> RobotState.getInstance().getFacePose();
        };
    Pose2d currentPose = RobotState.getInstance().getEstimatedPose();
    double strafeTargetRobotRelative = targetPose.minus(currentPose).getX();
    return strafeTargetRobotRelative;
  }
}

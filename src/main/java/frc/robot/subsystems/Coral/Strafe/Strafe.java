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
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.RobotState.ArmStrafeState;
import frc.robot.SuperStructure.BranchSelection;
import frc.robot.SuperStructure.ScoringPosition;
import frc.robot.subsystems.Coral.StrafeVisualizer;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Strafe extends SubsystemBase {
  private static final String TAG = "Strafe";
  private final StrafeIO io;
  private final StrafeIOInputsAutoLogged inputs = new StrafeIOInputsAutoLogged();

  public boolean atGoal;

  public static final double TRANSFER = 0.04401218;
  public static final double IDLE = TRANSFER;
  public static final double SLAM_CORAL = IDLE + 0.03;
  public static final double AVOIDING_COLLISIONS = TRANSFER;
  public static final double PREPL4 = TRANSFER; // TODO change
  public static final double PREPL3 = PREPL4; // TODO change
  public static final double PREPL2 = PREPL4; // TODO change

  public static final double HOME = IDLE;

  public static double strafeSetpoint;
  /* These should not be run this competition, only for post vision robot */
  public static final double SCOREL4 = PREPL4;
  // TODO these shouldn't ever be run this comp.
  public static final double SCOREL3 = PREPL4; // TODO change
  public static final double SCOREL2 = PREPL4; // TODO change

  public static final double FLIP_OUT = 0.0762;

  private static final double MAX_HEIGHT_L2 = 0.180; // Still hits igus sometimes

  private static final LoggedTunableNumber STRAFE_KP_SIM =
      new LoggedTunableNumber(TAG + "Strafe/strafeKP", CoralStrafeConstants.Sim.kP);
  private static final LoggedTunableNumber STRAFE_KD_SIM =
      new LoggedTunableNumber(TAG + "Strafe/strafeKD", CoralStrafeConstants.Sim.kD);
  private static final LoggedTunableNumber STRAFE_KV_SIM =
      new LoggedTunableNumber(TAG + "Strafe/strafeKV", CoralStrafeConstants.Sim.kV);
  private static final LoggedTunableNumber STRAFE_ALIGN_TOLERANCE_AMPS =
      new LoggedTunableNumber(TAG + "Strafe/strafeAlignAmps", 15);
  private static final LoggedTunableNumber STRAFE_CLOSEDLOOPTOLERANCE =
      new LoggedTunableNumber(TAG + "Strafe/strafeClosedLoopTolerance", 0.05);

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

    RobotState.getInstance().setStrafeSetpointMeters(strafeSetpoint);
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

    atGoal = atPosition(strafeDistance);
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
    strafeDistance =
        MathUtil.clamp(
            strafeDistance, CoralStrafeConstants.MIN_HEIGHT, CoralStrafeConstants.MAX_HEIGHT);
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
    io.setEncoder(
        RobotState.metersToRotationsElevator(TRANSFER, ElevatorConstants.drumRadiusMeters));
    // io.resetEncoder();
  }

  public Command home() {
    return this.run(() -> io.setVoltage(-1.0))
        .until(() -> inputs.torqueCurrent < -30.0)
        .finallyDo(
            (interrupted) -> {
              io.setVoltage(0.0);
              if (!interrupted) {
                io.setEncoder(
                    RobotState.metersToRotationsElevator(
                        TRANSFER, ElevatorConstants.drumRadiusMeters));
                // io.resetEncoder();
                setHomed(true);
              }
            });
  }

  public boolean didStrafeHitReef() {
    return inputs.inductionSensor || inputs.torqueCurrent > 30;
    // return Math.abs(
    //         RobotState.rotationsToMetersElevator(
    //                 inputs.closedLoopReference, CoralStrafeConstants.DRUM_RADIUS_METERS)
    //             - inputs.meters)
    //     > STRAFE_CLOSEDLOOPTOLERANCE.get();
    // return Math.abs(inputs.torqueCurrent) > STRAFE_ALIGN_TOLERANCE_AMPS.get();
  }

  public Command alignWithReef(Supplier<ScoringPosition> state) {
    if (state.get() == ScoringPosition.L2) {
      return alignWithReef(MAX_HEIGHT_L2);
    }
    return alignWithReef();
  }

  public Command alignWithReef() {
    return alignWithReef(CoralStrafeConstants.MAX_HEIGHT);
  }

  public Command alignWithReef(double maxDistance) {
    return Commands.sequence(
        setStateNaive(() -> Strafe.FLIP_OUT).withDeadline(Commands.waitSeconds(2)),
        this.run(() -> setVoltage(1))
            .until(
                () ->
                    didStrafeHitReef()
                        || inputs.meters >= (CoralStrafeConstants.MAX_HEIGHT - 0.01)
                        || inputs.meters >= maxDistance),
        this.runOnce(() -> setVoltage(0)).withName("Align Strafe with Reef"));
  }

  public Command setStateNaive(Supplier<Double> strafeDistance) {
    return this.run(() -> clampedPID(strafeDistance.get())).withName("Set Strafe State Naive");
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

  public Command naiveUntilPosition(Supplier<Double> strafeDistance) {
    return setStateNaive(strafeDistance)
        .until(() -> atPosition(strafeDistance.get()))
        .andThen(stopCommand());
  }

  public Command alignToBranch(Supplier<Boolean> left) {
    return Commands.run(
        () -> {
          double strafeTargetRobotRelative = strafeAlignTargetRobotRelative(left);
          Pose2d currentPose = RobotState.getInstance().getEstimatedPose();
          Logger.recordOutput(
              "Strafe/StrafeTargetFieldRelative",
              currentPose.transformBy(
                  new Transform2d(strafeTargetRobotRelative, 0, new Rotation2d(Math.PI / 2))));
          Logger.recordOutput(
              "Strafe/StrafeSetpointBranch",
              RobotState.strafeMetersToRobotRelative(strafeTargetRobotRelative));
          clampedPID(RobotState.strafeMetersToRobotRelative(strafeTargetRobotRelative));
        },
        this);
  }

  // Why does this exist?
  public double strafeAlignGoal(Supplier<Boolean> left) {
    return RobotState.strafeMetersToRobotRelative(strafeAlignTargetRobotRelative(left));
  }

  public double strafeAlignTargetRobotRelative(Supplier<Boolean> left) {
    Pose2d targetPose =
        left.get()
            ? RobotState.getInstance().getLeftBranchPose()
            : RobotState.getInstance().getRightBranchPose();
    Pose2d currentPose = RobotState.getInstance().getEstimatedPose();
    double strafeTargetRobotRelative = targetPose.minus(currentPose).getX();
    return strafeTargetRobotRelative;
  }

  public Command alignToBranchSelection(Supplier<BranchSelection> branch) {
    return Commands.defer(
        () -> {
          if (branch.get() == BranchSelection.NONE) {
            return Commands.none(); // No branch selected, do nothing
          }
          return alignToBranch(branch.get() == BranchSelection.LEFT ? () -> true : () -> false);
        },
        Set.of(this));
  }

  // Just get rid of the booleans totally
  public boolean branchToBoolean(BranchSelection branch) {
    if (branch == BranchSelection.LEFT) {
      return true;
    } else if (branch == BranchSelection.RIGHT) {
      return false;
    }
    return false; // Default to false for NONE or any other unexpected value
  }

  // public Command alignStrafeToBranchPosition(Supplier<Pose2d> poseSupplier, Supplier<Pose2d>
  // branchSupplier) {
  //   return this.run(() -> {
  //         Pose2d pose = poseSupplier.get();
  //         Pose2d branch = branchSupplier.get();
  //         double strafeDistance;
  //         clampedPID(strafeDistance);
  //       });
  // }
}

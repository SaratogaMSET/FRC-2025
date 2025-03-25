package frc.robot.subsystems.Hang;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Hang extends SubsystemBase {
  private static final String TAG = "Climb";

  private final HangIO climbIO;

  private final ClimbIOInputsAutoLogged climbInputs = new ClimbIOInputsAutoLogged();
  // private ClimbVisualizer visualizer;
  // private ClimbVisualizer climbSetpointVisualizer;

  public static double climbSetpointGoal;
  public boolean atGoal;

  public static final double IDLE = Units.degreesToRadians(90); // TODO
  public static final double CLIMB_POSITION = 1; // TODO

  private static final LoggedTunableNumber CLIMB_KP_SIM =
      new LoggedTunableNumber(TAG + "/climbKP", ClimberConstants.Sim.kP);
  private static final LoggedTunableNumber CLIMB_KD_SIM =
      new LoggedTunableNumber(TAG + "/climbKD", ClimberConstants.Sim.kD);
  private static final LoggedTunableNumber CLIMB_KG_SIM =
      new LoggedTunableNumber(TAG + "/climbKG", ClimberConstants.Sim.kG);
  private static final LoggedTunableNumber CLIMB_KV_SIM =
      new LoggedTunableNumber(TAG + "/climbKV", ClimberConstants.Sim.kV);

  private ProfiledPIDController climbPID;
  private ArmFeedforward climbFF;

  public Hang(HangIO climbIO) {
    this.climbIO = climbIO;

    climbPID =
        new ProfiledPIDController(
            CLIMB_KP_SIM.get(),
            0,
            CLIMB_KD_SIM.get(),
            new TrapezoidProfile.Constraints(
                3 * Math.PI / ClimberConstants.TIME_TO_GOAL,
                6 * Math.PI / (ClimberConstants.TIME_TO_GOAL * ClimberConstants.TIME_TO_GOAL)));

    climbFF = new ArmFeedforward(0, CLIMB_KG_SIM.get(), CLIMB_KV_SIM.get());

    // visualizer = new ArmVisualizer("Climb", null);
    // climbSetpointVisualizer = new ArmVisualizer("ClimbSetpoints", new
    // Color8Bit(Color.kBlueViolet));
  }

  @Override
  public void periodic() {
    climbIO.updateInputs(climbInputs);
    Logger.processInputs("Climb", climbInputs);

    // visualizer.update(getPosRads());

    updateControllers();

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/ClimbCommand", this.getCurrentCommand().getName());
  }

  private void updateControllers() {
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () -> climbPID.setPID(CLIMB_KP_SIM.get(), 0, CLIMB_KD_SIM.get()),
        CLIMB_KP_SIM,
        CLIMB_KD_SIM);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () -> climbFF = new ArmFeedforward(0, CLIMB_KG_SIM.get(), CLIMB_KV_SIM.get()),
        CLIMB_KG_SIM,
        CLIMB_KV_SIM);
  }

  public void clampedPID(double armAngle) {
    clampedPID(armAngle, false);
  }

  public void clampedPID(double climbAngle, boolean slow) {
    MathUtil.clamp(climbAngle, ClimberConstants.MIN_ANGLE, ClimberConstants.MAX_ANGLE); // TODO

    if (Robot.isReal()) {
      climbIO.setMotionMagicVoltage(climbAngle);
    } else {
      climbPIDF(climbAngle);
    }

    atGoal = atPosition(climbAngle);

    Logger.recordOutput("SubsystemGoals/Climb Setpoint Radians", climbAngle);

    climbSetpointGoal = climbAngle;
  }

  /**
   * Unclamped
   *
   * @param climbAngle radians
   */
  private void climbPIDF(double climbAngle) {
    // climbSetpointVisualizer.update(climbPID.getSetpoint().position);

    climbIO.setVoltage(
        climbPID.calculate(climbInputs.climbRad, climbAngle)
            + climbFF.calculate(climbPID.getSetpoint().position, climbPID.getSetpoint().velocity));
  }

  public double getPosRads() {
    return climbInputs.climbRad;
  }

  public void setVoltage(double voltage) {
    climbIO.setVoltage(voltage);
  }

  public Command setVoltageState(double voltage) {
    return this.run(() -> setVoltage(voltage));
  }

  public boolean atPosition(double climbAngle) {
    climbAngle = MathUtil.clamp(climbAngle, ClimberConstants.MIN_ANGLE, ClimberConstants.MAX_ANGLE);

    boolean climbAtGoal =
        EqualsUtil.epsilonEquals(getPosRads(), climbAngle, Units.degreesToRadians(3));
    Logger.recordOutput("SubsystemGoals/ClimbAtGoal?", climbAtGoal);
    return climbAtGoal;
  }

  public boolean atPosition(double climbAngle, double degreeEpsilon) {
    climbAngle = MathUtil.clamp(climbAngle, ClimberConstants.MIN_ANGLE, ClimberConstants.MAX_ANGLE);

    boolean climbAtGoal =
        EqualsUtil.epsilonEquals(getPosRads(), climbAngle, Units.degreesToRadians(degreeEpsilon));
    Logger.recordOutput("SubsystemGoals/ClimbAtGoal?", climbAtGoal);
    return climbAtGoal;
  }

  public Command holdPosition() {
    return this.run(() -> clampedPID(RobotState.roundToNearestThouandths(getPosRads())))
        .withName("Hold Climb Position");
  }

  public void stopClimb() {
    climbIO.stop();
  }

  public void hangRotations(double rotations) {
    while (!atPosition(rotations)) {
      climbIO.setVoltage(10);
    }
    stopClimb();
  }

  public Command hangRotationsCommand(double rotations) {
    return this.run(() -> hangRotations(rotations));
  }

  public void setBrakeMode(boolean enabled) {
    climbIO.setBrakeMode(enabled);
  }
}

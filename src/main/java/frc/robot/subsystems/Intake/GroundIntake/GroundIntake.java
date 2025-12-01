package frc.robot.subsystems.Intake.GroundIntake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.GroundIntakeConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.subsystems.Intake.GroundIntakeVisualizer;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.function.DoubleSupplier;
import lombok.Getter;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;

public class GroundIntake extends SubsystemBase {
  private static final String TAG = "GroundIntake";

  private final GroundIntakeIO groundIntakeIO;
  private final GroundIntakeIOInputsAutoLogged groundIntakeInputs =
      new GroundIntakeIOInputsAutoLogged();

  public boolean atGoal;

  @Getter @Setter public boolean deployed = false;

  private static final LoggedTunableNumber GROUND_INTAKE_KP_SIM =
      new LoggedTunableNumber("GroundIntake/groundIntakeKPSIM", GroundIntakeConstants.Sim.kP);
  private static final LoggedTunableNumber GROUND_INTAKE_KD_SIM =
      new LoggedTunableNumber("GroundIntake/groundIntakeKDSIM", GroundIntakeConstants.Sim.kD);
  private static final LoggedTunableNumber GROUND_INTAKE_KG_SIM =
      new LoggedTunableNumber("GroundIntake/groundIntakeKGSIM", GroundIntakeConstants.Sim.kG);
  private static final LoggedTunableNumber GROUND_INTAKE_KV_SIM =
      new LoggedTunableNumber("GroundIntake/groundIntakeKVSIM", GroundIntakeConstants.Sim.kV);

  private static final LoggedTunableNumber GROUND_INTAKE_KP_REAL =
      new LoggedTunableNumber("GroundIntake/groundIntakeKPREAL", GroundIntakeConstants.Real.kP);
  private static final LoggedTunableNumber GROUND_INTAKE_KD_REAL =
      new LoggedTunableNumber("GroundIntake/groundIntakeKDREAL", GroundIntakeConstants.Real.kD);
  private static final LoggedTunableNumber GROUND_INTAKE_KG_REAL =
      new LoggedTunableNumber("GroundIntake/groundIntakeKGREAL", GroundIntakeConstants.Real.kG);
  private static final LoggedTunableNumber GROUND_INTAKE_KV_REAL =
      new LoggedTunableNumber("GroundIntake/groundIntakeKVREAL", GroundIntakeConstants.Real.kV);

  /*#TODO
   * Add another LoggedTunableNumber for a moveableSetpoint!
   * The idea is that you will be able to update this number through the dashboard to change the setpoint of the ground intake
   *Logger.recordOutput(Stringkey, x data);
   */
  private static final LoggedTunableNumber GROUND_INTAKE_MOVEABLE_SETPOINT =
      new LoggedTunableNumber("GroundIntake/movableSetpoint", 1);

  public static final double STOW = 1.5;
  public static final double INTAKING = 0.25;
  public static final double HALF_POSITION = 0.835;
  public static final double HANG = GroundIntakeConstants.MAX_ANGLE;

  public static double groundIntakeSetpointGoal;

  ProfiledPIDController groundIntakePID;
  ArmFeedforward groundIntakeFF;

  double setpointRads = 0;

  private GroundIntakeVisualizer visualizer;

  private final Alert motorDisconnectedAlert;
  private final Alert encoderDisconnectedAlert;

  public GroundIntake(GroundIntakeIO groundIntakeIO) {
    this.groundIntakeIO = groundIntakeIO;
    if (Robot.isSimulation()) {
      groundIntakePID =
          new ProfiledPIDController(
              GROUND_INTAKE_KP_SIM.get(),
              0,
              GROUND_INTAKE_KD_SIM.get(),
              new TrapezoidProfile.Constraints(1, 2));
      groundIntakeFF =
          new ArmFeedforward(0, GROUND_INTAKE_KG_SIM.get(), GROUND_INTAKE_KV_SIM.get());
    } else if (Robot.isReal()) {
      groundIntakePID =
          new ProfiledPIDController(
              GROUND_INTAKE_KP_REAL.get(),
              0,
              GROUND_INTAKE_KD_REAL.get(),
              new TrapezoidProfile.Constraints(12, 24));
      groundIntakeFF =
          new ArmFeedforward(0, GROUND_INTAKE_KG_REAL.get(), GROUND_INTAKE_KV_REAL.get());
    }

    groundIntakePID.enableContinuousInput(0, 2 * Math.PI);
    visualizer = new GroundIntakeVisualizer("GroundIntake", null);
    motorDisconnectedAlert = new Alert("Ground Intake Motor Disconnected", AlertType.kError);
    encoderDisconnectedAlert = new Alert("Ground Intake Encoder Disconnected", AlertType.kError);
    SmartDashboard.putData(
        "GroundIntake/SmartDashboard/movableSetpoint/moveToGroundIntakeAngle",
        setGroundIntakeState(() -> GROUND_INTAKE_MOVEABLE_SETPOINT.get()));
  }

  @Override
  public void periodic() {
    groundIntakeIO.updateInputs(groundIntakeInputs);
    Logger.processInputs("Ground Intake", groundIntakeInputs);

    /* #TODO
     * Log a new command that moves the groundIntake to whatever angle the LoggedTunableNumber moveableSetpoint is at
     *
     * Logger.recordOutput("GroundIntake/movableSetpoint/Command", GROUND_INTAKE_MOVEABLE_SETPOINT);
     */

    RobotState.getInstance().setGroundIntakeRads(getAngleRads());
    visualizer.update(
        getAngleRads(),
        RobotState.getInstance().getGroundIntakeRollerRadsPerSec(),
        RobotState.getInstance().getCoralFeederRollerRadsPerSec());
    RobotState.getInstance().setGroundIntakeSetpointRadians(groundIntakeSetpointGoal);

    if (this.getCurrentCommand() != null)
      Logger.recordOutput(
          "CurrentCommands/GroundIntakeCommand", this.getCurrentCommand().getName());

    updateControllers();

    motorDisconnectedAlert.set(!groundIntakeInputs.motorConnected);
    encoderDisconnectedAlert.set(!groundIntakeInputs.encoderConnected);
  }

  /* run periodically or every loop iteration */
  private void updateControllers() {
    if (Robot.isSimulation()) {
      LoggedTunableNumber.ifChanged(
          hashCode(),
          () -> groundIntakePID.setPID(GROUND_INTAKE_KP_SIM.get(), 0, GROUND_INTAKE_KD_SIM.get()),
          GROUND_INTAKE_KP_SIM,
          GROUND_INTAKE_KD_SIM);
      LoggedTunableNumber.ifChanged(
          hashCode(),
          () ->
              groundIntakeFF =
                  new ArmFeedforward(0, GROUND_INTAKE_KG_SIM.get(), GROUND_INTAKE_KV_SIM.get()),
          GROUND_INTAKE_KG_SIM,
          GROUND_INTAKE_KV_SIM);
    } else if (Robot.isReal()) {
      LoggedTunableNumber.ifChanged(
          hashCode(),
          () -> groundIntakePID.setPID(GROUND_INTAKE_KP_REAL.get(), 0, GROUND_INTAKE_KD_REAL.get()),
          GROUND_INTAKE_KP_REAL,
          GROUND_INTAKE_KD_REAL);
      LoggedTunableNumber.ifChanged(
          hashCode(),
          () ->
              groundIntakeFF =
                  new ArmFeedforward(0, GROUND_INTAKE_KG_REAL.get(), GROUND_INTAKE_KV_REAL.get()),
          GROUND_INTAKE_KG_REAL,
          GROUND_INTAKE_KV_REAL);
    }
  }

  public void setVoltage(double voltage) {
    groundIntakeIO.setVoltage(voltage);
  }

  public double getAngleRads() {
    return groundIntakeInputs.groundIntakeRad;
  }

  public void clampedPID(double angleRads) {
    angleRads =
        MathUtil.clamp(angleRads, GroundIntakeConstants.MIN_ANGLE, GroundIntakeConstants.MAX_ANGLE);
    this.setpointRads = angleRads;
    runPID(angleRads);

    Logger.recordOutput("SubsystemGoals/GroundIntake Setpoint", angleRads);

    groundIntakeSetpointGoal = setpointRads;
  }

  private void runPID(double angleRads) {
    Logger.recordOutput("Debug/GroundIntakeSetpoint", groundIntakePID.getSetpoint().position);

    groundIntakeIO.setVoltage(
        groundIntakePID.calculate(groundIntakeInputs.groundIntakeRad, angleRads)
            + groundIntakeFF.calculate(getAngleRads(), 0));
  }

  public Command resetController() {
    return this.runOnce(() -> groundIntakePID.reset(new State(getAngleRads(), 0)));
  }

  public boolean atPosition(double angleRads) {
    angleRads =
        MathUtil.clamp(angleRads, GroundIntakeConstants.MIN_ANGLE, GroundIntakeConstants.MAX_ANGLE);
    boolean atGoal = EqualsUtil.epsilonEquals(getAngleRads(), angleRads, Units.degreesToRadians(3));
    Logger.recordOutput("SubsystemGoals/GroundIntake At Goal?", atGoal);
    return atGoal;
  }

  public Command setGroundIntakeState(double angleRads) {
    return this.run(() -> clampedPID(angleRads)).withName("Set Ground Intake State");
  }

  public Command setGroundIntakeState(DoubleSupplier angleSupplier) {
    return this.run(() -> clampedPID(angleSupplier.getAsDouble()))
        .withName("Set Ground Intake State");
  }

  public Command setStateUntilAtPosition(double angleRads) {
    return setGroundIntakeState(angleRads)
        .until(() -> atPosition(angleRads))
        .withName("Set Ground Intake State Until At Position");
  }

  public Command setVoltageState(DoubleSupplier voltage) {
    return this.run(() -> groundIntakeIO.setVoltage(voltage.getAsDouble()))
        .withName("Ground Intake Voltage");
  }
}

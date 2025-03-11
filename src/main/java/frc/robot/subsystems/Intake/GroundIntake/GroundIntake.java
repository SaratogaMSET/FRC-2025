package frc.robot.subsystems.Intake.GroundIntake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.GroundIntakeConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.subsystems.Intake.GroundIntakeVisualizer;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class GroundIntake extends SubsystemBase {
  private static final String TAG = "GroundIntake";

  private final GroundIntakeIO groundIntakeIO;
  private final GroundIntakeIOInputsAutoLogged groundIntakeInputs =
      new GroundIntakeIOInputsAutoLogged();

  public boolean atGoal;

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

  public static final double IDLE = Units.degreesToRadians(90); // TBD
  public static final double INTAKING = Units.degreesToRadians(0); // TBD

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
              new TrapezoidProfile.Constraints(
                  (Math.PI * 2) / GroundIntakeConstants.TIME_TO_GOAL,
                  (Math.PI * 4)
                      / (GroundIntakeConstants.TIME_TO_GOAL * GroundIntakeConstants.TIME_TO_GOAL)));
      groundIntakeFF =
          new ArmFeedforward(0, GROUND_INTAKE_KG_SIM.get(), GROUND_INTAKE_KV_SIM.get());
    } else if (Robot.isReal()) {
      groundIntakePID =
          new ProfiledPIDController(
              GROUND_INTAKE_KP_REAL.get(),
              0,
              GROUND_INTAKE_KD_REAL.get(),
              new TrapezoidProfile.Constraints(
                  (Math.PI * 2) / GroundIntakeConstants.TIME_TO_GOAL,
                  (Math.PI * 4)
                      / (GroundIntakeConstants.TIME_TO_GOAL * GroundIntakeConstants.TIME_TO_GOAL)));
      groundIntakeFF =
          new ArmFeedforward(0, GROUND_INTAKE_KG_REAL.get(), GROUND_INTAKE_KV_REAL.get());
    }

    visualizer = new GroundIntakeVisualizer("GroundIntake", null);
    motorDisconnectedAlert = new Alert("Ground Intake Motor Disconnected", AlertType.kError);
    encoderDisconnectedAlert = new Alert("Ground Intake Encoder Disconnected", AlertType.kError);
  }

  @Override
  public void periodic() {
    groundIntakeIO.updateInputs(groundIntakeInputs);
    Logger.processInputs("Ground Intake", groundIntakeInputs);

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

    Logger.recordOutput(TAG + "/PID/kG", groundIntakeFF.getKg());
    Logger.recordOutput(TAG + "/PID/kV", groundIntakeFF.getKv());
    Logger.recordOutput(TAG + "/PID/kP", groundIntakePID.getP());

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

  public double getAngleRads() {
    return groundIntakeInputs.groundIntakeRad;
  }

  public void runToSetpoint(double angleRads) {
    MathUtil.clamp(angleRads, GroundIntakeConstants.MIN_ANGLE, GroundIntakeConstants.MAX_ANGLE);
    this.setpointRads = angleRads;
    if (Robot.isReal()) {
      groundIntakeIO.setProfiledMotionMagic(angleRads, 0);
    } else {
      runPID(angleRads);
    }

    Logger.recordOutput("SubsystemGoals/GroundIntake Setpoint", angleRads);
    atGoal = atPosition(angleRads);

    groundIntakeSetpointGoal = setpointRads;
  }

  private void runPID(double angleRads) {
    groundIntakeIO.setVoltage(
        groundIntakePID.calculate(groundIntakeInputs.groundIntakeRad, angleRads)
            + groundIntakeFF.calculate(
                groundIntakePID.getSetpoint().position, groundIntakePID.getSetpoint().velocity));
    Logger.recordOutput(TAG + "/Ground Intake Setpoint", angleRads);
  }

  public boolean atPosition(double angleRads) {
    angleRads =
        MathUtil.clamp(angleRads, GroundIntakeConstants.MIN_ANGLE, GroundIntakeConstants.MAX_ANGLE);
    boolean atGoal = EqualsUtil.epsilonEquals(getAngleRads(), angleRads, Units.degreesToRadians(3));
    Logger.recordOutput("SubsystemGoals/GroundIntake At Goal?", atGoal);
    return atGoal;
  }

  public Command setGroundIntakeState(double angleRads) {
    return this.run(() -> runToSetpoint(angleRads));
  }

  public Command stopCommand() {
    return this.runOnce(() -> groundIntakeIO.stop())
        .andThen(new InstantCommand(() -> groundIntakeIO.setBrakeMode(false)));
  }
}

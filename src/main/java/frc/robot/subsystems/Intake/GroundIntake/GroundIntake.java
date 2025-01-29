package frc.robot.subsystems.Intake.GroundIntake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.GroundIntakeConstants;
import frc.robot.Robot;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class GroundIntake extends SubsystemBase {
  private final GroundIntakeIO groundIntakeIO;
  private final GroundIntakeIOInputsAutoLogged groundIntakeInputs =
      new GroundIntakeIOInputsAutoLogged();

  private static final LoggedTunableNumber GROUND_INTAKE_KP_SIM =
      new LoggedTunableNumber("GroundIntake/groundIntakeKP", GroundIntakeConstants.Sim.kP);
  private static final LoggedTunableNumber GROUND_INTAKE_KD_SIM =
      new LoggedTunableNumber("GroundIntake/groundIntakeKD", GroundIntakeConstants.Sim.kD);
  private static final LoggedTunableNumber GROUND_INTAKE_KG_SIM =
      new LoggedTunableNumber("GroundIntake/groundIntakeKG", GroundIntakeConstants.Sim.kG);
  private static final LoggedTunableNumber GROUND_INTAKE_KV_SIM =
      new LoggedTunableNumber("GroundIntake/groundIntakeKV", GroundIntakeConstants.Sim.kV);

  ProfiledPIDController groundIntakePID; // = new PIDController(GroundIntakeConstants.Sim.kP, 0,
  // GroundIntakeConstants.Sim.kD);
  ArmFeedforward groundIntakeFF; // = new ArmFeedforward(0, GroundIntakeConstants.Sim.kG,
  // GroundIntakeConstants.Sim.kV);

  double groundIntakeSetpointRads = 0;

  private GroundIntakeVisualizer visualizer;

  public GroundIntake(GroundIntakeIO groundIntakeIO) {
    this.groundIntakeIO = groundIntakeIO;
    groundIntakePID =
        new ProfiledPIDController(
            GROUND_INTAKE_KP_SIM.get(),
            0,
            GROUND_INTAKE_KD_SIM.get(),
            new TrapezoidProfile.Constraints(
                (Math.PI * 2) / GroundIntakeConstants.TIME_TO_GOAL,
                (Math.PI * 4)
                    / (GroundIntakeConstants.TIME_TO_GOAL * GroundIntakeConstants.TIME_TO_GOAL)));
    groundIntakeFF = new ArmFeedforward(0, GROUND_INTAKE_KG_SIM.get(), GROUND_INTAKE_KV_SIM.get());
    visualizer = new GroundIntakeVisualizer(this);
  }

  @Override
  public void periodic() {
    groundIntakeIO.updateInputs(groundIntakeInputs);
    visualizer.periodic();
    Logger.processInputs("Ground Intake", groundIntakeInputs);
    if (this.getCurrentCommand() != null)
      Logger.recordOutput(
          "CurrentCommands/GroundIntakeCommand", this.getCurrentCommand().getName());
    updateControllers();
    Logger.recordOutput("PID/kG", groundIntakeFF.getKg());
    Logger.recordOutput("PID/kV", groundIntakeFF.getKv());
    Logger.recordOutput("PID/kP", groundIntakePID.getP());
  }

  /* run periodically or every loop iteration */
  private void updateControllers() {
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
  }

  public double getAngleRads() {
    return groundIntakeInputs.groundIntakeRad;
  }

  public void clampedPID(double angleRads) {
    MathUtil.clamp(angleRads, GroundIntakeConstants.MIN_ANGLE, GroundIntakeConstants.MAX_ANGLE);
    this.groundIntakeSetpointRads = angleRads;
    if (Robot.isReal()) {
      // real pid
    } else {
      groundIntakeSetPID(groundIntakeSetpointRads);
    }
  }

  private void groundIntakeSetPID(double angleRads) {
    groundIntakeIO.setVoltage(
        groundIntakePID.calculate(groundIntakeInputs.groundIntakeRad, angleRads)
            + groundIntakeFF.calculate(
                groundIntakePID.getSetpoint().position, groundIntakePID.getSetpoint().velocity));
    Logger.recordOutput("Ground Intake/Ground Intake Setpoint", angleRads);
  }

  public Command setGroundIntakeState(double angleRads) {
    return this.run(() -> clampedPID(angleRads));
  }

  public Command setVoltage() {
    return this.run(
        () ->
            groundIntakeIO.setVoltage(
                groundIntakeFF.calculate(groundIntakeInputs.groundIntakeRad, 0)));
  }
}

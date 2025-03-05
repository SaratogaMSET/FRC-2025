package frc.robot.subsystems.Coral.Strafe;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.Constants.CoralConstants.CoralStrafeConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;

public class Strafe extends SubsystemBase {
private static final String TAG = "Strafe";
  private final StrafeIO io;
  private final StrafeIOInputsAutoLogged inputs = new StrafeIOInputsAutoLogged();

  private static final LoggedTunableNumber STRAFE_KP_SIM =
      new LoggedTunableNumber(TAG + "Strafe/strafeKP", CoralStrafeConstants.Sim.kP);
  private static final LoggedTunableNumber STRAFE_KD_SIM =
      new LoggedTunableNumber(TAG + "Strafe/strafeKD", CoralStrafeConstants.Sim.kD);
  private static final LoggedTunableNumber STRAFE_KV_SIM =
      new LoggedTunableNumber(TAG + "Strafe/strafeKV", CoralStrafeConstants.Sim.kV);

  private ProfiledPIDController strafePID;
  private ElevatorFeedforward strafeFF;

  public Strafe(StrafeIO io) {
    this.io = io;
    strafePID =
        new ProfiledPIDController(
            STRAFE_KP_SIM.get(),
            0,
            STRAFE_KD_SIM.get(),
            new TrapezoidProfile.Constraints(1.5739618, 22.19198));
    strafeFF = new ElevatorFeedforward(0, 0, STRAFE_KV_SIM.get());
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Coral Strafe", inputs);

    RobotState.getInstance().setStrafePosMeters(getPosMeters());

    updateControllers();

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/StrafeCommand", this.getCurrentCommand().getName());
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
    MathUtil.clamp(
        strafeDistance, CoralStrafeConstants.MIN_HEIGHT, CoralStrafeConstants.MAX_HEIGHT);

    if (Robot.isReal()) {
      io.setMotionMagicVoltage(strafeDistance, 0);
    } else {
      PID(strafeDistance);
    }

    Logger.recordOutput("Arm/Strafe Setpoint Meters", strafeDistance);
  }

  private void PID(double strafeDistance) {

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
    boolean strafeAtGoal =
        EqualsUtil.epsilonEquals(getPosMeters(), strafeDistance, Units.inchesToMeters(3));

    Logger.recordOutput("Coral/lateratorAtGoal?", strafeAtGoal);
    return strafeAtGoal;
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
        .until(() -> inputs.torqueCurrent < -20.0)
        .finallyDo(
            (interrupted) -> {
              io.setVoltage(0.0);
              if (!interrupted) io.resetEncoder();
            });
  }

  public boolean didStrafeHitReef() {
    return inputs.torqueCurrent > 20.0;
  }

  public Command alignWithReef() {
    return this.run(() -> io.setVoltage(1.0))
        .until(
            () ->
                didStrafeHitReef()
                    || inputs.meters
                        >= (CoralStrafeConstants.MAX_HEIGHT))
        .andThen(this.run(() -> io.setVoltage(0.0))) // runs indefinetly
        .withName("Align Strafe with Reef");
  }

  public Command setStateNaive(double strafeDistance) {
    return this.run(() -> clampedPID(strafeDistance))
        .until(() -> atPosition(strafeDistance))
        .withName("Set Strafe State Naive");
  }
}

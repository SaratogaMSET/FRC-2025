package frc.robot.subsystems.Flywheel;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.FlywheelConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Flywheel extends SubsystemBase {
  private final FlywheelIO flywheelIO;
  private final FlywheelIOInputsAutoLogged flywheelInputs = new FlywheelIOInputsAutoLogged();

  private final PIDController pidController =
      new PIDController(0, 0, 0); // add gains, preferably make them constants
  private SimpleMotorFeedforward feedforward =
      new SimpleMotorFeedforward(0, 0, 0); // add gains, preferably make them constants
  // Logged Tunable Numbers
  private static final LoggedTunableNumber FLYWHEEL_KP_SIM =
      new LoggedTunableNumber("Flywheel/FlywheelKP", FlywheelConstants.FLYWHEEL_KP_SIM);
  private static final LoggedTunableNumber FLYWHEEL_KD_SIM =
      new LoggedTunableNumber("Flywheel/FlywheelKD", FlywheelConstants.FLYWHEEL_KD_SIM);
  private static final LoggedTunableNumber FLYWHEEL_KG_SIM =
      new LoggedTunableNumber("Flywheel/FlywheelKG", FlywheelConstants.FLYWHEEL_KG_SIM);
  private static final LoggedTunableNumber FLYWHEEL_KV_SIM =
      new LoggedTunableNumber("Flywheel/FlywheelV", FlywheelConstants.FLYWHEEL_KV_SIM);
  private static final LoggedTunableNumber MOVEABLE_SETPOINT =
      new LoggedTunableNumber("Flywheel/Moveable Setpoint", 5);

  private double setpoint = 0.0;

  public Flywheel(FlywheelIO io) {
    this.flywheelIO = io;
    SmartDashboard.putData("Flywheel/Voltage", setVoltageState(10));
    SmartDashboard.putData("Flywheel/Velocity", setVelocity(() -> 10.0));
    SmartDashboard.putData("Flywheel/Stop Spin", stopSpin());
    SmartDashboard.putData("Flywheel/movable set point", movetoMoveableSetPoint());
  }

  @Override
  public void periodic() {
    flywheelIO.updateInputs(flywheelInputs);
    Logger.processInputs(getName(), flywheelInputs);

    updateControllers();
    updateRobotState();

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/FlyWheelCommand", this.getCurrentCommand().getName());
  }

  private void updateControllers() {

    if (Robot.isSimulation()) {
      LoggedTunableNumber.ifChanged(
          hashCode(),
          () -> pidController.setPID(FLYWHEEL_KP_SIM.get(), 0, FLYWHEEL_KD_SIM.get()),
          FLYWHEEL_KP_SIM,
          FLYWHEEL_KD_SIM);
      LoggedTunableNumber.ifChanged(
          hashCode(),
          () -> feedforward = new SimpleMotorFeedforward(0, FLYWHEEL_KV_SIM.get(), 0),
          FLYWHEEL_KG_SIM,
          FLYWHEEL_KV_SIM);
    }
  }

  private void runPID(double RPM) {
    setpoint = RPM;

    Logger.recordOutput("Debug/GroundIntakeSetpoint", pidController.getSetpoint());

    flywheelIO.setVoltage(
        pidController.calculate(flywheelInputs.angVelocityRadians, RPM)
            + feedforward.calculate(RPM, 0));
  }

  public void setVoltage(double voltage) {
    flywheelIO.setVoltage(voltage);
  }

  public double getAngularVelocityRPM() { // need to convert from radians per second to RPM
    return Units.radiansPerSecondToRotationsPerMinute(flywheelInputs.angVelocityRadians);
  }

  private void updateRobotState() {
    // add new properties to RobotState.java as needed (prob current and goal velocities)
    RobotState.getInstance().setFlywheelCurrent(flywheelInputs.current);
    RobotState.getInstance().setFlywheelTargetVelocity(setpoint);
  }

  public Command movetoMoveableSetPoint() {
    return setVelocity(() -> MOVEABLE_SETPOINT.get());
  }

  public boolean atSpeed(double RPM) {
    boolean atGoal =
        EqualsUtil.epsilonEquals(
            getAngularVelocityRPM(), RPM, Units.radiansPerSecondToRotationsPerMinute(0));
    Logger.recordOutput("SubsystemGoals/Flywheel At Goal?", atGoal);
    return atGoal;
  }

  public Command setVoltageState(double voltage) {
    return this.run(() -> flywheelIO.setVoltage(voltage)).withName("Flywheel Voltage");
  }

  public Command setVelocity(Supplier<Double> RPM) {
    return this.run(() -> runPID(RPM.get())).withName("Flywheel Velocity");
  }

  public Command stopSpin() {
    return setVoltageState(0).withName("Flywheel Stop Spin");
  }
}

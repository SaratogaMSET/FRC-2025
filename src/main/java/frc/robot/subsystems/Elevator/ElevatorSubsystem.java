package frc.robot.subsystems.Elevator;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.ExponentialProfile;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class ElevatorSubsystem extends SubsystemBase {
  // Device number and CAN ID can only be entered later

  ElevatorIO io;
  public static final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

  private static final LoggedTunableNumber ELEVATOR_KP_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKP", ElevatorConstants.Sim.kP);
  private static final LoggedTunableNumber ELEVATOR_KD_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKD", ElevatorConstants.Sim.kD);
  private static final LoggedTunableNumber ELEVATOR_KG_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKG", ElevatorConstants.Sim.kG);
  private static final LoggedTunableNumber ELEVATOR_KV_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKV", ElevatorConstants.Sim.kV);
  private static final LoggedTunableNumber ELEVATOR_KA_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKA", ElevatorConstants.Sim.kA);
  private static final LoggedTunableNumber ELEVATOR_KS_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKS", ElevatorConstants.Sim.kS);
  private static final LoggedTunableNumber ELEVATOR_MAXV_SIM =
      new LoggedTunableNumber("Elevator/ElevatorMAXV", ElevatorConstants.maxV);

  private ElevatorVisualizer visualizer = new ElevatorVisualizer("ElevatorVisualizer", null);
  private final SysIdRoutine sysId;
  private ElevatorFeedforward feedforward;
  public static double step = 0.0;
  public static double speed = 1.0;

  private ExponentialProfile profile;
  private PIDController pid;
  private ExponentialProfile.State setpoint = new ExponentialProfile.State(0, 0);

  public ElevatorSubsystem(ElevatorIO io) {
    this.io = io;
    if (Robot.isReal()) {
      feedforward =
          new ElevatorFeedforward(
              ELEVATOR_KS_SIM.get(),
              ELEVATOR_KG_SIM.get(),
              ELEVATOR_KV_SIM.get(),
              ELEVATOR_KA_SIM.get());
      profile =
          new ExponentialProfile(
              ExponentialProfile.Constraints.fromCharacteristics(
                  ELEVATOR_MAXV_SIM.get(), ELEVATOR_KV_SIM.get(), ELEVATOR_KA_SIM.get()));

      pid = new PIDController(ELEVATOR_KP_SIM.get(), 0.0, ELEVATOR_KD_SIM.get());
      resetEncoders();

    } else if (Robot.isSimulation()) {
      feedforward =
          new ElevatorFeedforward(
              ELEVATOR_KS_SIM.get(),
              ELEVATOR_KG_SIM.get(),
              ELEVATOR_KV_SIM.get(),
              ELEVATOR_KA_SIM.get());
      profile =
          new ExponentialProfile(
              ExponentialProfile.Constraints.fromCharacteristics(
                  ELEVATOR_MAXV_SIM.get(), ELEVATOR_KV_SIM.get(), ELEVATOR_KA_SIM.get()));
      pid = new PIDController(ELEVATOR_KP_SIM.get(), 0.0, ELEVATOR_KD_SIM.get());
      resetEncoders();
    } else {
      feedforward =
          new ElevatorFeedforward(
              ELEVATOR_KS_SIM.get(),
              ELEVATOR_KG_SIM.get(),
              ELEVATOR_KV_SIM.get(),
              ELEVATOR_KA_SIM.get());
      profile =
          new ExponentialProfile(
              ExponentialProfile.Constraints.fromCharacteristics(
                  ELEVATOR_MAXV_SIM.get(), ELEVATOR_KV_SIM.get(), ELEVATOR_KA_SIM.get()));
      pid = new PIDController(ELEVATOR_KP_SIM.get(), 0.0, ELEVATOR_KD_SIM.get());
      resetEncoders();
    }
    io.resetLeftEncoder();
    io.resetRightEncoder();

    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(0.5).per(Second),
                Volts.of(4),
                null,
                (state) -> Logger.recordOutput("Elevator/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> {
                  setVoltage(voltage.in(Volts), voltage.in(Volts));
                },
                null,
                this));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(getName(), inputs);

    RobotState.getInstance().setElevatorPosition(getAverageExtension());

    updateControllers();
    visualizer.update(getAverageExtension());

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/Elevator", this.getCurrentCommand().getName());
  }

  public double getAverageExtension() {
    return (inputs.carriagePositionMeters[0] + inputs.carriagePositionMeters[1]) / 2;
  }

  public double getAverageVelocity() {
    return (inputs.elevatorVelocityMetersPerSec[0] + inputs.elevatorVelocityMetersPerSec[1]) / 2;
  }

  public void setVoltage() { // TODO: Don't to this, its ambiguous naming
    setVoltage(ELEVATOR_KG_SIM.get(), ELEVATOR_KG_SIM.get());
  }

  public Command setVoltageState(
      double voltage1, double voltage2) { // TODO: This is a Command Factory. Make more of these
    return this.run(() -> setVoltage(voltage1, voltage2));
  }

  public void setVoltage(double voltage1, double voltage2) {
    if (Robot.isReal()) {
      if ((getAverageExtension() >= ElevatorConstants.SOFT_LIMIT_HEIGHT && voltage1 > 0)
          || (getAverageExtension() <= 0.0 && voltage1 < 0)) {
        io.setVoltage(0.0, 0.0);
      } else {
        io.setVoltage(voltage1, voltage2);
      }
    } else {
      io.setVoltage(voltage1, voltage2);
    }
  }

  public void resetEncoders() {
    io.resetLeftEncoder();
    io.resetRightEncoder();
  }

  // Extends the Elevator
  public void clampedPID(double goal) {
    goal = MathUtil.clamp(goal, 0.0, ElevatorConstants.SOFT_LIMIT_HEIGHT);

    setpoint = new ExponentialProfile.State(getAverageExtension(), getAverageVelocity());
    var goalState = new ExponentialProfile.State(goal, 0);

    var next = profile.calculate(0.020, setpoint, goalState);

    // With the setpoint value we run PID control like normal
    double pidOutput1 = pid.calculate(inputs.carriagePositionMeters[0], next.position) / speed;
    double pidOutput2 = pid.calculate(inputs.carriagePositionMeters[1], next.position) / speed;

    double ff = feedforward.calculate(setpoint.velocity);

    setVoltage(pidOutput1 + ff, pidOutput2 + ff);
  }

  public void resetController() {
    pid.reset();
  }

  public static void stepIncrement() {
    step += 1.0 / 3.0;
    if (step > 1) {
      step = 0;
    }
    Logger.recordOutput("Step Value", step);
  }

  public Command setElevatorState(double meters) { // TODO: Good job here
    return this.run(() -> this.clampedPID(meters)).until(() -> isAtSetpoint(meters));
  }

  // I overloaded setVoltage that if there are no arguments it defaults to ELEVATOR_KG_SIM
  // TODO: Don't overload it. It's ambiguous naming. Call it setVoltageKG
  public Command defaultCommand() {
    // Actually I'd rather you not do this and declare the default command inside the RobotContainer
    // itself.
    // TODO: like in robotContainer:
    // elevator.setDefaultCommand(elevator.setVoltageState(ELEVATOR_KG_SIM, ELEVATOR_KG_SIM))
    // It's easier to debug default commands when u can see them in robotContainer directly.
    return this.run(
        () -> {
          this.setVoltage();
        });
  }

  /*public Command elevatorHomeCommand() {
    return this.run(() -> clampedPID(0.0))
        .until(() -> inputs.elevatorCurrentAmpsStator[0] < -20.0)
        .finallyDo(
            (interrupted) -> {
              io.setVoltage(0.0, 0.0);
              if (!interrupted) resetEncoders();
              ;
            });
  }*/

  // Checks if the elevator is at the setpoint
  public boolean isAtSetpoint(double goal) { // TODO: call it atSetpoint not isAtSetpoint
    // if (Math.abs(inputs.carriagePositionMeters[0] - goal) < 0.01) {
    // TODO: use equals utils. And should be nonStatic(changed it for u already)
    if (EqualsUtil.epsilonEqualsLoose(getAverageExtension(), goal)) {
      return true;
    } else return false;
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysId.quasistatic(direction);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysId.dynamic(direction);
  }

  public Command sysIdDynamicFront() {
    return sysIdDynamic(SysIdRoutine.Direction.kForward);
  }

  public Command sysIdDynamicReverse() {
    return sysIdDynamic(SysIdRoutine.Direction.kForward);
  }

  public Command sysIdQuasistaticFront() {
    return sysIdQuasistatic(SysIdRoutine.Direction.kForward);
  }

  public Command sysIdQuasistaticReverse() {
    return sysIdQuasistatic(SysIdRoutine.Direction.kForward);
  }

  private void updateControllers() {
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () -> pid.setPID(ELEVATOR_KP_SIM.get(), 0, ELEVATOR_KD_SIM.get()),
        ELEVATOR_KP_SIM,
        ELEVATOR_KD_SIM);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () ->
            feedforward =
                new ElevatorFeedforward(
                    ELEVATOR_KS_SIM.get(),
                    ELEVATOR_KG_SIM.get(),
                    ELEVATOR_KV_SIM.get(),
                    ELEVATOR_KA_SIM.get()),
        ELEVATOR_KS_SIM,
        ELEVATOR_KG_SIM,
        ELEVATOR_KV_SIM,
        ELEVATOR_KA_SIM);
  }
}

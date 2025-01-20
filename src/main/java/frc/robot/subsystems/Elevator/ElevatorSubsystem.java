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
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class ElevatorSubsystem extends SubsystemBase {
  // Device number and CAN ID can only be entered later

  ElevatorIO io;
  /*
   * private final Servo leftFlipOut =
   * new Servo(ElevatorConstants.LEFTSERVO_CHANNEL); // TODO: CHANGE CONSTANTSs
   * private final Servo rightFlipOut =
   * new Servo(ElevatorConstants.RIGHTSERVO_CHANNEL); // TODO: CHANGE CONSTANTSs
   */
  public static final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private static final LoggedTunableNumber ELEVATOR_KP_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKP", ElevatorConstants.Sim.kP);
  private static final LoggedTunableNumber ELEVATOR_KD_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKD", ElevatorConstants.Sim.kD);
  private static final LoggedTunableNumber ELEVATOR_KG_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKG", ElevatorConstants.Sim.kG);
  private static final LoggedTunableNumber ELEVATOR_KV_SIM =
      new LoggedTunableNumber("Elevator/ElevatorKV", ElevatorConstants.Sim.kV);

  // private ElevatorVisualizer visualizer= new
  // ElevatorVisualizer("ElevatorVisualizer", null);
  private final SysIdRoutine sysId;
  private ElevatorFeedforward feedforward;
  public static double step = 0.0;

  // private ExponentialProfile profile;
  private PIDController pid;
  private double goal = 0;
  private ExponentialProfile.State setpoint = new ExponentialProfile.State(0, 0);

  public ElevatorSubsystem(ElevatorIO io) {
    this.io = io;
    if (Robot.isReal()) {
      feedforward =
          new ElevatorFeedforward(
              ElevatorConstants.kS,
              ElevatorConstants.kG,
              ElevatorConstants.kV,
              ElevatorConstants.kA);
      // profile = new
      // ExponentialProfile(ExponentialProfile.Constraints.fromCharacteristics(
      // Elevator.maxV, Elevator.kV, Elevator.kA));
      pid = new PIDController(ElevatorConstants.kP, 0.0, ElevatorConstants.kD);
      resetEncoders();
      // TODO: CHECK

    } else if (Robot.isSimulation()) {
      feedforward =
          new ElevatorFeedforward(
              ElevatorConstants.Sim.kS,
              ElevatorConstants.Sim.kG,
              ElevatorConstants.Sim.kV,
              ElevatorConstants.Sim.kA);
      // profile = new
      // ExponentialProfile(ExponentialProfile.Constraints.fromCharacteristics(
      // Elevator.maxV, Elevator.Sim.kV, Elevator.Sim.kA));
      pid = new PIDController(ElevatorConstants.Sim.kP, 0.0, ElevatorConstants.Sim.kD);
      resetEncoders();
      // TODO: CHECK
    } else {
      feedforward =
          new ElevatorFeedforward(
              ElevatorConstants.kS,
              ElevatorConstants.kG,
              ElevatorConstants.kV,
              ElevatorConstants.kA);
      // profile = new
      // ExponentialProfile(ExponentialProfile.Constraints.fromCharacteristics(
      // Elevator.maxV, Elevator.kV, Elevator.kA));
      pid = new PIDController(ElevatorConstants.kP, 0.0, ElevatorConstants.kD);
      resetEncoders();
      // TODO: CHECK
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

  /*
   * public boolean getHallEffectState() {
   * return inputs.hallEffectTriggered;
   * }
   */

  public double getAverageExtension() {
    return (inputs.carriagePositionMeters[0] + inputs.carriagePositionMeters[1]) / 2;
  }

  public double getAverageVelocity() {
    return (inputs.elevatorVelocityMetersPerSec[0] + inputs.elevatorVelocityMetersPerSec[1]) / 2;
  }

  public double getSecondStageLength() {
    return inputs.secondStagePositionMeters;
  }

  public void setVoltage(double voltage1, double voltage2) {
    if (Robot.isReal()) {
      if ((getAverageExtension() >= ElevatorConstants.SOFT_LIMIT_HEIGHT && voltage1 > 0)
          || (getAverageExtension() <= 0.0 && voltage1 < 0)) {
        io.leftSetVoltage(0.0);
        io.rightSetVoltage(0.0);
      } else {
        io.leftSetVoltage(voltage1);
        io.rightSetVoltage(voltage2);
      }
    } else {
      io.setVoltage(voltage1);
      io.setVoltage(voltage2);
    }
  }

  public void resetEncoders() {
    io.resetLeftEncoder();
    io.resetRightEncoder();
  }

  // Extends the Elevator

  // Set Setpoint slower is basically SetSetpoint except divides pid output by
  // counter, to make it slower
  public void setSetpointSlower(double goal) {
    goal = MathUtil.clamp(goal, 0.0, ElevatorConstants.SOFT_LIMIT_HEIGHT);

    // setpoint = new ExponentialProfile.State(getAverageExtension(),
    // getAverageVelocity());
    // var goalState = new ExponentialProfile.State(goal, 0);

    // var next = profile.calculate(0.020, setpoint, goalState);

    // With the setpoint value we run PID control like normal
    double pidOutput1 =
        (pid.calculate(inputs.carriagePositionMeters[0], goal)) / (ElevatorConstants.Sim.counter);
    double pidOutput2 =
        (pid.calculate(inputs.carriagePositionMeters[1], goal)) / (ElevatorConstants.Sim.counter);
    double ff = Math.signum(goal) * ElevatorConstants.kG;
    double voltage1 = (pidOutput1 + ff);
    double voltage2 = (pidOutput2 + ff);

    setVoltage(voltage1, voltage2);

    // setVoltage(pidOutput1, pidOutput2);
  }

  public void setSetpoint(double goal) {
    goal = MathUtil.clamp(goal, 0.0, ElevatorConstants.SOFT_LIMIT_HEIGHT);

    // setpoint = new ExponentialProfile.State(getAverageExtension(),
    // getAverageVelocity());
    // var goalState = new ExponentialProfile.State(goal, 0);

    // var next = profile.calculate(0.020, setpoint, goalState);

    // With the setpoint value we run PID control like normal
    double pidOutput1 = pid.calculate(inputs.carriagePositionMeters[0], goal);
    double pidOutput2 = pid.calculate(inputs.carriagePositionMeters[1], goal);
    double ff = Math.signum(goal) * ElevatorConstants.kG;

    setVoltage(pidOutput1 + ff, pidOutput2 + ff);
    // setVoltage(pidOutput1, pidOutput2);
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

  public void setSetpointVibs() {
    goal = MathUtil.clamp(step, 0.0, ElevatorConstants.SOFT_LIMIT_HEIGHT);

    // setpoint = new ExponentialProfile.State(getAverageExtension(),
    // getAverageVelocity());
    // var goalState = new ExponentialProfile.State(goal, 0);

    // var next = profile.calculate(0.020, setpoint, goalState);

    // With the setpoint value we run PID control like normal
    double pidOutput1 = (pid.calculate(inputs.carriagePositionMeters[0], goal));
    double pidOutput2 = (pid.calculate(inputs.carriagePositionMeters[1], goal));

    Logger.recordOutput("pidOutput1", pidOutput1);
    Logger.recordOutput("pidOut2", pidOutput2);
    Logger.recordOutput("GOAl", goal);

    double ff = Math.signum(goal) * ElevatorConstants.kG;
    double voltage1 = (pidOutput1 + ff);
    double voltage2 = (pidOutput2 + ff);

    setVoltage(voltage1, voltage2);
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysId.quasistatic(direction);
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysId.dynamic(direction);
  }

  public Command upCommand(SysIdRoutine.Direction direction) {
    return sysId.dynamic(direction);
  }

  public Command downCommand(SysIdRoutine.Direction direction) {
    return sysId.dynamic(direction);
  }

  @Override
  public void periodic() {

    io.updateInputs(inputs);

    Logger.processInputs(getName(), inputs);

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/Elevator", this.getCurrentCommand().getName());
  }
}

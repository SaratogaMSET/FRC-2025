package frc.robot.subsystems.Elevator;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.ExponentialProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.SuperStructure.ScoringPosition;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Elevator extends SubsystemBase {
  // Device number and CAN ID can only be entered later

  private static final String TAG = "Elevator";

  ElevatorIO io;
  public static final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

  public static final double IDLE = 0; // TBD
  public static final double TRANSFER = 0; // TBD
  public static final double PREPL4 = Constants.ElevatorConstants.HARD_LIMIT_HEIGHT; // TBD
  public static final double PREPL3 = Constants.ElevatorConstants.HARD_LIMIT_HEIGHT / 2; // TBD
  public static final double PREPL2 = 0; // TBD

  public static final double SCOREL4 =
      Constants.ElevatorConstants.HARD_LIMIT_HEIGHT - Units.inchesToMeters(2); // TBD
  public static final double SCOREL3 =
      (Constants.ElevatorConstants.HARD_LIMIT_HEIGHT / 2) - Units.inchesToMeters(2); // TBD
  public static final double SCOREL2 = 0; // TBD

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

  private ElevatorVisualizer visualizer = new ElevatorVisualizer("ElevatorReal", null);
  private ElevatorVisualizer setpointVisualizer =
      new ElevatorVisualizer("ElevatorSetpoint", new Color8Bit(Color.kTeal));

  private final SysIdRoutine sysId;
  private ElevatorFeedforward feedforward;
  public static double step = 0.0;
  public static double speed = 1.0;

  private ExponentialProfile profile;
  private PIDController pid;
  private ExponentialProfile.State currentState = new ExponentialProfile.State(0, 0);

  public Elevator(ElevatorIO io) {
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
                  setVoltage(voltage.in(Volts));
                },
                null,
                this));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(getName(), inputs);

    RobotState.getInstance().setElevatorHeightMeters(getAverageExtension());

    updateControllers();
    visualizer.update(getAverageExtension());

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/Elevator", this.getCurrentCommand().getName());
    Logger.recordOutput("HangSubsystem/PistonExtended", inputs.gearboxPistonValue);
  }

  public double getAverageExtension() {
    return inputs.positionMeters;
  }

  public double getAverageVelocity() {
    return inputs.velocityMetersPerSec;
  }

  public void setVoltageKG() {
    setVoltage(ELEVATOR_KG_SIM.get());
  }

  public Command setVoltageState(double voltage1) {
    return this.run(() -> setVoltage(voltage1));
  }
  public Command StopVoltageState(double voltage1) {
    return this.run(() -> setVoltage(voltage1));
  }
  public double getElevatorHeight() {
    return getAverageExtension();
  }

  // TODO: refactor
  public void setVoltage(double voltage1) {
    if (Robot.isReal()) {
      if ((getAverageExtension() >= ElevatorConstants.SOFT_LIMIT_HEIGHT && voltage1 > 0)
          || (getAverageExtension() <= 0.0 && voltage1 < 0)) {
        io.setVoltage(0.0);
      } else {
        io.setVoltage(voltage1);
      }
    } else {
      io.setVoltage(voltage1);
    }
  }

  public void resetEncoders() {
    io.resetLeftEncoder();
    io.resetRightEncoder();
  }

  // Extends the Elevator
  public void clampedPID(double goal) {
    goal = MathUtil.clamp(goal, 0.0, ElevatorConstants.HARD_LIMIT_HEIGHT);
    Logger.recordOutput("Elevator/Goal", goal);

    currentState = new ExponentialProfile.State(getAverageExtension(), getAverageVelocity());
    var goalState = new ExponentialProfile.State(goal, 0);

    var next = profile.calculate(0.020, currentState, goalState);

    // With the setpoint value we run PID control like normal
    double pidOutput1 = pid.calculate(getAverageExtension(), next.position) / speed;
    // double pidOutput2 = pid.calculate(inputs.carriagePositionMeters[1], next.position) / speed;

    double ff = feedforward.calculate(next.velocity);

    setpointVisualizer.update(next.position);

    setVoltage(
        pidOutput1
            + ff); // TODO: If is real, use IO.positionToruqeCurrentThing(just pass in the clamped
    // goal).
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

  public Command setElevatorState(double meters) {
    return this.run(() -> this.clampedPID(meters)); // .until(() -> atSetpoint(meters));
  }

  

  public Command setPrepElevatorState(Supplier<ScoringPosition> state) {
    return Commands.defer(
        () -> {
          if (state.get() == ScoringPosition.L2) return setElevatorState(PREPL2);
          if (state.get() == ScoringPosition.L3) return setElevatorState(PREPL3);
          if (state.get() == ScoringPosition.L4) return setElevatorState(PREPL4);
          return new InstantCommand();
        },
        Set.of(this));
  }

  public Command setScoreElevatorState(Supplier<ScoringPosition> state) {
    return Commands.defer(
        () -> {
          if (state.get() == ScoringPosition.L2) return setElevatorState(SCOREL2);
          if (state.get() == ScoringPosition.L3) return setElevatorState(SCOREL3);
          if (state.get() == ScoringPosition.L4) return setElevatorState(SCOREL4);
          return new InstantCommand();
        },
        Set.of(this));
  }

  public Command shootGearboxPiston() {
    return Commands.runOnce(() -> io.setGearboxPistonState(Value.kForward));
    // return this.run(() -> io.setGearboxPistonState(Value.kForward));
  }

  // TODO: write these
  public Command elevatorHomeCommand() {
    return Commands.none();
    // return this.run(() -> this.clampedPID(0.0))
    // .until(
    //     () ->
    //         0 < inputs.elevatorPowerWatts
    //             && inputs.elevatorPowerWatts < 5
    //             && inputs.elevatorCurrentAmpsStator[0] < 400
    //             && inputs.elevatorCurrentAmpsStator[0] > 0)
    // .finallyDo(
    //     (interrupted) -> {
    //       if (!interrupted) resetEncoders();
    //       ;
    //     });
  }

  // Checks if the elevator is at the setpoint

  /**
   * THIS SHOULD BE THE ONLY BOUNDS CHECKING CODE RUN FROM THIS SUBSYSTEM. IT HAS TUNED UNITS
   *
   * @param goal Position Meters
   * @return True if at position, false if not
   */
  public boolean atPosition(double goal) {
    goal = MathUtil.clamp(goal, 0, ElevatorConstants.HARD_LIMIT_HEIGHT);
    boolean atGoal = EqualsUtil.epsilonEquals(getAverageExtension(), goal, Units.inchesToMeters(1));
    Logger.recordOutput("Elevator/atGoal?", atGoal);
    return atGoal;
  }

  public boolean atPrepPosition(ScoringPosition state) {
    if (state == ScoringPosition.L2) return atPosition(PREPL2);
    if (state == ScoringPosition.L3) return atPosition(PREPL3);
    if (state == ScoringPosition.L4) return atPosition(PREPL4);
    return false;
  }

  public boolean atScorePosition(ScoringPosition state) {
    if (state == ScoringPosition.L2) return atPosition(SCOREL2);
    if (state == ScoringPosition.L3) return atPosition(SCOREL3);
    if (state == ScoringPosition.L4) return atPosition(SCOREL4);
    return false;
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

  public Command upSixInches() {
    return setElevatorState(Units.inchesToMeters(6));
  }

  public Command downToZero() {
    return setElevatorState(0);
  }

  public Command moveUpVoltage() {
    return setVoltageState(2);
  }

  public Command moveDownVoltage() {
    return setVoltageState(2);
  }
}

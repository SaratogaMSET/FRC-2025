package frc.robot.subsystems.Elevator;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.ExponentialProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Robot;
import frc.robot.RobotState;
import frc.robot.SuperStructure.ScoringPosition;
import frc.robot.commands.SuperStructure.HoldElevator;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Elevator extends SubsystemBase {
  // Device number and CAN ID can only be entered later

  public static double elevatorSetpointGoal;

  ElevatorIO io;
  public static final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

  public static final double TRANSFER = 0.06227279; // TBD

  public static final double HAND_OFF_CLAW = 0.3053149 + Units.inchesToMeters(0.125); // TBD
  public static final double IDLE = 0.14806957;
  public static final double INTAKE_CLAW_GRAB = 0.414137 + Units.inchesToMeters(0.125);
  public static final double SLAM_CORAL = 0.265533;
  public static final double STICK_OUT = HAND_OFF_CLAW + Units.inchesToMeters(0.125); // TODO fix

  public static final double NO_COLLISION_FEEDER = TRANSFER;
  public static final double NO_COLLISION_MICKY = 0.486;

  // Arm is angled wrong in svr.
  public static final double PREPL4 = 0.656547992;
  public static final double PREPL3 = 0.0018994517; // 0.0
  public static final double PREPL2 = ElevatorConstants.HARD_LIMIT_HEIGHT;

  public static final double PREP_ALGAE_REMOVAL_HIGH = 0.4345;
  public static final double PREP_ALGAE_REMOVAL_LOW = 0.06317;

  public static final double INTERMEDIATE_ALGAE_REMOVAL_HIGH = 0.34814 - Units.inchesToMeters(0.5);
  public static final double INTERMEDIATE_ALGAE_REMOVAL_LOW = 0;

  public static final double SCOREL4 = PREPL4;
  public static final double SCOREL3 = 0.23100255;
  public static final double SCOREL2 = 0.420129496;

  public static final double HANG = 0.0;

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

  private static final LoggedTunableNumber ELEVATOR_CURRENT_TEST =
      new LoggedTunableNumber("Elevator/Current Amps to Test", 0);

  private static final LoggedTunableNumber ELEVATOR_SETPOINT_METERS =
      new LoggedTunableNumber("Elevator/Meters to Test", 0.54545);

  private ElevatorVisualizer visualizer = new ElevatorVisualizer("ElevatorReal", null);
  private ElevatorVisualizer setpointVisualizer =
      new ElevatorVisualizer("ElevatorSetpoint", new Color8Bit(Color.kTeal));

  private ElevatorFeedforward feedforward;
  public static double step = 0.0;
  public static double speed = 1.0;

  public boolean atGoal;

  private ExponentialProfile profile;
  private PIDController pid;
  private ExponentialProfile.State currentState = new ExponentialProfile.State(0, 0);

  private Servo servo = new Servo(ElevatorConstants.SERVO_PORT_PWM);
  private final Alert masterDisconnectedAlert;

  public Elevator(ElevatorIO io) {
    this.io = io;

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
    masterDisconnectedAlert =
        new Alert("Disconnected master motor on elevator.", Alert.AlertType.kError);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(getName(), inputs);

    RobotState.getInstance().setElevatorHeightMeters(getAverageExtension());

    // Interpolate between possible CG's
    RobotState.getInstance()
        .setCenterGravityHeightMeters(
            Units.inchesToMeters(
                MathUtil.interpolate(
                    13, 18, getAverageExtension() / ElevatorConstants.HARD_LIMIT_HEIGHT)));

    updateControllers();
    visualizer.update(getAverageExtension());

    RobotState.getInstance().setElevatorSetpointMeters(elevatorSetpointGoal);

    Logger.recordOutput("Debug/COG", RobotState.getInstance().getCenterGravityHeightMeters());

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/Elevator", this.getCurrentCommand().getName());
    masterDisconnectedAlert.set(!inputs.masterConnected);
  }

  public double getAverageExtension() {
    return inputs.positionMeters;
  }

  public double getAverageVelocity() {
    return inputs.velocityMetersPerSec;
  }

  @Deprecated(forRemoval = true)
  public void setVoltageKG() {
    setVoltage(ELEVATOR_KG_SIM.get());
  }

  public Command setVoltageState(double voltage1) {
    return this.run(() -> setVoltage(voltage1));
  }

  public double getElevatorHeight() {
    return getAverageExtension();
  }

  public void setVoltage(double voltage1) {
    io.setVoltage(voltage1);
  }

  public void resetEncoders() {
    io.resetEncoder();
  }

  public void stopElevator() {
    io.stop();
  }

  /**
   * @param enabled True = brake, False = coast
   */
  public void setBrakeMode(boolean enabled) {
    io.setBrakeMode(enabled);
  }

  // Extends the Elevator
  public void clampedPID(double goal) {
    goal = MathUtil.clamp(goal, 0.0, ElevatorConstants.HARD_LIMIT_HEIGHT);
    Logger.recordOutput("SubsystemGoals/Elevator Goal Meters", goal);

    if (Robot.isReal()) {
      io.setProfiledMotionMagicVoltage(goal);
    } else {
      currentState = new ExponentialProfile.State(getAverageExtension(), getAverageVelocity());
      var goalState = new ExponentialProfile.State(goal, 0);

      var next = profile.calculate(0.020, currentState, goalState);

      // With the setpoint value we run PID control like normal
      double pidOutput1 = pid.calculate(getAverageExtension(), next.position) / speed;
      // double pidOutput2 = pid.calculate(inputs.carriagePositionMeters[1], next.position) / speed;

      double ff = feedforward.calculate(next.velocity);

      setpointVisualizer.update(next.position);

      setVoltage(pidOutput1 + ff);
    }

    atGoal = atPosition(goal);
    elevatorSetpointGoal = goal;
  }

  public void resetController() {
    pid.reset();
  }

  public Command setElevatorState(Supplier<Double> meters) {
    return this.run(() -> this.clampedPID(meters.get()));
  }

  public Command setPrepElevatorState(Supplier<ScoringPosition> state) {
    return Commands.defer(
        () -> {
          return switch (state.get()) {
            case L2 -> setElevatorState(() -> PREPL2);
            case L3 -> setElevatorState(() -> PREPL3);
            case L4 -> setElevatorState(() -> PREPL4);
            case ALGAE_REMOVAL_HIGH -> setElevatorState(() -> PREP_ALGAE_REMOVAL_HIGH);
            case ALGAE_REMOVAL_LOW -> setElevatorState(() -> PREP_ALGAE_REMOVAL_LOW);
            default -> new InstantCommand();
          };
          // if (state.get() == ScoringPosition.L2) return setElevatorState(() -> PREPL2);
          // if (state.get() == ScoringPosition.L3) return setElevatorState(() -> PREPL3);
          // if (state.get() == ScoringPosition.L4) return setElevatorState(() -> PREPL4);
          // return new InstantCommand();
        },
        Set.of(this));
  }

  public double scorePositionToPrepMeters(ScoringPosition state) {
    return switch (state) {
      case L2 -> PREPL2;
      case L3 -> PREPL3;
      case L4 -> PREPL4;
      case ALGAE_REMOVAL_HIGH -> PREP_ALGAE_REMOVAL_HIGH;
      case ALGAE_REMOVAL_LOW -> PREP_ALGAE_REMOVAL_LOW;
      default -> 0.0;
    };
    // if (state == ScoringPosition.L2) return PREPL2;
    // if (state == ScoringPosition.L3) return PREPL3;
    // if (state == ScoringPosition.L4) return PREPL4;
    // return 0.0; // Default case
  }

  public double scorePositionToIntermediateMeters(ScoringPosition state) {
    return switch (state) {
      case L2 -> PREPL2;
      case L3 -> PREPL3;
      case L4 -> PREPL4;
      case ALGAE_REMOVAL_HIGH -> INTERMEDIATE_ALGAE_REMOVAL_HIGH;
      case ALGAE_REMOVAL_LOW -> INTERMEDIATE_ALGAE_REMOVAL_LOW;
      default -> 0.0;
    };
    // if (state == ScoringPosition.L2) return INTERMEDIATE_SCOREL2;
    // if (state == ScoringPosition.L3) return INTERMEDIATE_SCOREL3;
    // if (state == ScoringPosition.L4) return INTERMEDIATE_SCOREL4;
    // return 0.0; // Default case
  }

  public double scorePositionToScoreMeters(ScoringPosition state) {
    return switch (state) {
      case L2 -> SCOREL2;
      case L3 -> SCOREL3;
      case L4 -> SCOREL4;
      case ALGAE_REMOVAL_HIGH -> INTERMEDIATE_ALGAE_REMOVAL_HIGH;
      case ALGAE_REMOVAL_LOW -> INTERMEDIATE_ALGAE_REMOVAL_LOW;
      default -> 0.0;
    };
    // if (state == ScoringPosition.L2) return SCOREL2;
    // if (state == ScoringPosition.L3) return SCOREL3;
    // if (state == ScoringPosition.L4) return SCOREL4;
    // return 0.0; // Default case
  }

  public Command setScoreElevatorState(Supplier<ScoringPosition> state) {
    return Commands.defer(
        () -> {
          return switch (state.get()) {
            case L2 -> setElevatorState(() -> SCOREL2);
            case L3 -> setElevatorState(() -> SCOREL3);
            case L4 -> setElevatorState(() -> SCOREL4);
            case ALGAE_REMOVAL_HIGH -> setElevatorState(() -> INTERMEDIATE_ALGAE_REMOVAL_HIGH);
            case ALGAE_REMOVAL_LOW -> setElevatorState(() -> INTERMEDIATE_ALGAE_REMOVAL_LOW);
            default -> new InstantCommand();
          };
          // if (state.get() == ScoringPosition.L2) return setElevatorState(() -> SCOREL2);
          // if (state.get() == ScoringPosition.L3) return setElevatorState(() -> SCOREL3);
          // if (state.get() == ScoringPosition.L4) return setElevatorState(() -> SCOREL4);
          // if (state.get() == ScoringPosition.ALGAE_REMOVAL_HIGH) return setElevatorState(() ->
          // INTERMEDIATE_ALGAE_REMOVAL_HIGH);
          // if (state.get() == ScoringPosition.ALGAE_REMOVAL_LOW) return setElevatorState(() ->
          // INTERMEDIATE_ALGAE_REMOVAL_LOW);
          // return new InstantCommand();
        },
        Set.of(this));
  }

  public Command elevatorHomeCommand() {
    return this.run(() -> io.setVoltage(-1))
        .until(() -> inputs.torqueCurrentAmps < -35.0)
        .finallyDo(
            (interrupted) -> {
              io.setVoltage(0.0);
              if (!interrupted) {
                resetEncoders();
                RobotState.getInstance().setElevatorHasHomed(true);
              }
              ;
            });
  }

  /**
   * THIS SHOULD BE THE ONLY BOUNDS CHECKING CODE RUN FROM THIS SUBSYSTEM. IT HAS TUNED UNITS Checks
   * if the elevator is at the setpoint
   *
   * @param goal Position Meters
   * @return True if at position, false if not
   */
  public boolean atPosition(double goal) {
    goal = MathUtil.clamp(goal, 0, ElevatorConstants.HARD_LIMIT_HEIGHT);
    boolean atGoal = EqualsUtil.epsilonEquals(getAverageExtension(), goal, 0.02);
    Logger.recordOutput("SubsystemGoals/ElevatorAtGoal?", atGoal);
    return atGoal;
  }

  public boolean atPrepPosition(ScoringPosition state) {
    return atPosition(scorePositionToPrepMeters(state));
    // return switch(state) {
    //   case L2 -> atPosition(PREPL2);
    //   case L3 -> atPosition(PREPL3);
    //   case L4 -> atPosition(PREPL4);
    //   case ALGAE_REMOVAL_HIGH -> atPosition(PREP_ALGAE_REMOVAL_HIGH);
    //   case ALGAE_REMOVAL_LOW -> atPosition(PREP_ALGAE_REMOVAL_LOW);
    //   default -> false;
    // };
    // if (state == ScoringPosition.L2) return atPosition(PREPL2);
    // if (state == ScoringPosition.L3) return atPosition(PREPL3);
    // if (state == ScoringPosition.L4) return atPosition(PREPL4);
    // return false;
  }

  public boolean atScorePosition(ScoringPosition state) {
    return atPosition(scorePositionToScoreMeters(state));
    // if (state == ScoringPosition.L2) return atPosition(SCOREL2);
    // if (state == ScoringPosition.L3) return atPosition(SCOREL3);
    // if (state == ScoringPosition.L4) return atPosition(SCOREL4);
    // return false;
  }

  public boolean atIntermediatePosition(ScoringPosition state) {
    return atPosition(scorePositionToIntermediateMeters(state));
    // if (state == ScoringPosition.L2) return atPosition(INTERMEDIATE_SCOREL2);
    // if (state == ScoringPosition.L3) return atPosition(INTERMEDIATE_SCOREL3);
    // if (state == ScoringPosition.L4) return atPosition(INTERMEDIATE_SCOREL4);
    // return false;
  }

  // Doesnt do anything for real robot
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

  public Command runServo() {
    return Commands.runOnce(() -> servo.setAngle(0));
  }

  public Command runTestCurrent() {
    return Commands.run(() -> io.setTorqueAmps(ELEVATOR_CURRENT_TEST.get()))
        .until(() -> atPosition(0))
        .andThen(Commands.run(() -> io.setTorqueAmps(-45))); // HOLD AMPS IS 45
  }

  public Command runTestPosition() {
    return Commands.defer(
        () -> setElevatorState(() -> ELEVATOR_SETPOINT_METERS.get()), Set.of(this));
  }

  public boolean isHomed() {
    return RobotState.getInstance().isElevatorHasHomed();
  }

  public void setHomed(boolean b) {
    RobotState.getInstance().setElevatorHasHomed(b);
  }

  public Command stateUntilPosition(Supplier<Double> meters) {
    return setElevatorState(meters).until(() -> atPosition(meters.get()));
  }

  public Command holdPosition() {
    return new HoldElevator(this);
  }

  // public Command holdPosition() {
  //   // double elevatorHeight = getAverageExtension();
  //   // return setElevatorState(() -> elevatorHeight);
  //   return setElevatorState(() -> RobotState.roundToNearest(getElevatorHeight(), 0.04));
  // }

  public boolean abovePosition(double meters) {
    return getAverageExtension() > meters;
  }
}

package frc.robot.subsystems.Arm;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.CoralArmConstants;
import frc.robot.Constants.CoralStrafeConstants;
import frc.robot.Robot;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {
  private final ArmIO armIO;
  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();

  private static final LoggedTunableNumber ARM_KP_SIM =
      new LoggedTunableNumber("Arm/armKP", CoralArmConstants.Sim.kP);
  private static final LoggedTunableNumber ARM_KD_SIM =
      new LoggedTunableNumber("Arm/armKD", CoralArmConstants.Sim.kD);
  private static final LoggedTunableNumber ARM_KG_SIM =
      new LoggedTunableNumber("Arm/armKG", CoralArmConstants.Sim.kG);
  private static final LoggedTunableNumber ARM_KV_SIM =
      new LoggedTunableNumber("Arm/armKV", CoralArmConstants.Sim.kV);
  private static final LoggedTunableNumber STRAFE_KP_SIM =
      new LoggedTunableNumber("Strafe/strafeKP", CoralStrafeConstants.Sim.kP);
  private static final LoggedTunableNumber STRAFE_KD_SIM =
      new LoggedTunableNumber("Strafe/strafeKD", CoralStrafeConstants.Sim.kD);
  private static final LoggedTunableNumber STRAFE_KV_SIM =
      new LoggedTunableNumber("Strafe/strafeKV", CoralStrafeConstants.Sim.kV);

  private final SysIdRoutine sysIdArm;

  private final SysIdRoutine sysIdStrafe;

  PIDController
      armPID; //  = new PIDController(CoralArmConstants.Sim.kP, 0, CoralArmConstants.Sim.kD);
  ArmFeedforward
      armFF; //  = new ArmFeedforward(0, CoralArmConstants.Sim.kG, CoralArmConstants.Sim.kV);

  PIDController strafePID;
  // new PIDController(CoralStrafeConstants.Sim.kP, 0, CoralStrafeConstants.Sim.kD);
  ElevatorFeedforward strafeFF; // = new ElevatorFeedforward(0, 0, CoralStrafeConstants.Sim.kV);

  private double armSetpointAngleRadians = 0;
  private double strafeSetpointDistanceMeters = 0;

  public Arm(ArmIO armIO) {
    this.armIO = armIO;

    armPID = new PIDController(ARM_KP_SIM.get(), 0, ARM_KD_SIM.get());
    armFF = new ArmFeedforward(0, ARM_KG_SIM.get(), ARM_KV_SIM.get());
    strafePID = new PIDController(STRAFE_KP_SIM.get(), 0, STRAFE_KD_SIM.get());
    strafeFF = new ElevatorFeedforward(0, 0, STRAFE_KV_SIM.get());
    sysIdArm =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(0.5).per(Second),
                Volts.of(4),
                null,
                (state) -> Logger.recordOutput("Arm/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> armIO.setArmVoltage(voltage.in(Volts)), null, this));
    sysIdStrafe =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(0.5).per(Second),
                Volts.of(4),
                null,
                (state) -> Logger.recordOutput("Strafe/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> armIO.setStrafeVoltage(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    armIO.updateInputs(armInputs);
    Logger.processInputs("Coral Arm", armInputs);

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/ArmCommand", this.getCurrentCommand().getName());
  }

  // this should always be run instead of setArmPID
  public void clampedPID(double armAngle, double strafeDistance) {
    MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);
    MathUtil.clamp(
        strafeDistance, CoralStrafeConstants.MIN_HEIGHT, CoralStrafeConstants.MAX_HEIGHT);
    this.armSetpointAngleRadians = armAngle;
    this.strafeSetpointDistanceMeters = strafeDistance;
    if (Robot.isReal()) {
      // armSetProfiledPID(angleRadians);
    } else if (Robot.isSimulation()) {
      armSetPID(armAngle, strafeDistance);
    }
    Logger.recordOutput("Arm/Arm Setpoint Radians", armAngle);
    Logger.recordOutput("Arm/Strafe Setpoint Meters", strafeDistance);
  }

  private void armSetPID(double armAngle, double strafeDistance) {
    armIO.setVoltage(
        armPID.calculate(armInputs.armRad, armAngle) + armFF.calculate(armAngle, 0),
        strafePID.calculate(armInputs.strafeMeters, strafeDistance) + strafeFF.calculate(0));
  }

  public void setClawState(boolean claw) {
    armIO.setClaw(claw);
  }

  public boolean getClawState() {
    return armInputs.claw;
  }

  public Command armZeroCommand() {
    return setArmState(0, strafeSetpointDistanceMeters).withName("Arm Zero Command");
  }

  public Command armOneCommand() {
    return setArmState(-1, strafeSetpointDistanceMeters).withName("Arm Negative One Command");
  }

  public Command threeDPrinterZeroCommand() {
    return setArmState(armSetpointAngleRadians, 0).withName("3d Printing Arm Zero Command");
  }

  public Command threeDPrinterOneCommand() {
    return setArmState(armSetpointAngleRadians, 1).withName("3d Printing Arm One Command");
  }

  public Command defaultCommand() {
    return setArmState(0, 0).withName("Arm and 3d Printing Arm Default Command");
  }

  public Command openClaw() {
    return this.run(() -> setClawState(true)).withName("Claw Open Command");
  }

  public Command closeClaw() {
    return this.run(() -> setClawState(false)).withName("Claw Close Command");
  }

  public Command setArmState(double armAngle, double strafeDistance) {
    return this.run(() -> clampedPID(armAngle, strafeDistance));
  }

  public Command setArmState(double armAngle, double strafeDistance, boolean claw) {
    return this.run(
        () -> {
          clampedPID(armAngle, strafeDistance);
          setClawState(claw);
        });
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistaticArm(SysIdRoutine.Direction direction) {
    return sysIdArm.quasistatic(direction);
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamicArm(SysIdRoutine.Direction direction) {
    return sysIdArm.dynamic(direction);
  }

  public Command forwardCommandArm(SysIdRoutine.Direction direction) {
    return sysIdQuasistaticArm(SysIdRoutine.Direction.kForward);
  }

  public Command reverseCommandArm(SysIdRoutine.Direction direction) {
    return sysIdQuasistaticArm(SysIdRoutine.Direction.kReverse);
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistaticStrafe(SysIdRoutine.Direction direction) {
    return sysIdStrafe.quasistatic(direction);
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamicStrafe(SysIdRoutine.Direction direction) {
    return sysIdStrafe.dynamic(direction);
  }

  public Command forwardCommandStrafe(SysIdRoutine.Direction direction) {
    return sysIdQuasistaticStrafe(SysIdRoutine.Direction.kForward);
  }

  public Command reverseCommandStrafe(SysIdRoutine.Direction direction) {
    return sysIdQuasistaticStrafe(SysIdRoutine.Direction.kReverse);
  }
}

package frc.robot.subsystems.Arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CoralArmConstants;
import frc.robot.Constants.CoralStrafeConstants;
import frc.robot.Robot;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {
  private final ArmIO armIO;
  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();

  PIDController armPID = new PIDController(CoralArmConstants.Sim.kP, 0, CoralArmConstants.Sim.kD);
  ArmFeedforward armFF = new ArmFeedforward(0, CoralArmConstants.Sim.kG, CoralArmConstants.Sim.kV);

  PIDController strafePID =
      new PIDController(CoralStrafeConstants.Sim.kP, 0, CoralStrafeConstants.Sim.kD);
  ElevatorFeedforward strafeFF = new ElevatorFeedforward(0, 0, CoralStrafeConstants.Sim.kD);

  private double armSetpointAngleRadians = 0;
  private double strafeSetpointDistanceMeters = 0;

  public Arm(ArmIO armIO) {
    this.armIO = armIO;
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
        strafePID.calculate(armInputs.strafeMeters, strafeDistance));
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
}

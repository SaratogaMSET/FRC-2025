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

  private double armAngle = 0;
  private double strafeDistance = 0;

  private boolean claw = false;

  public Arm(ArmIO armIO) {
    this.armIO = armIO;
  }

  @Override
  public void simulationPeriodic() {
    armIO.updateInputs(armInputs);
    Logger.processInputs("Coral Arm", armInputs);
  }

  public void setArmState(double armAngle, double strafeDistance) {
    MathUtil.clamp(armAngle, CoralArmConstants.MIN_ANGLE, CoralArmConstants.MAX_ANGLE);
    MathUtil.clamp(
        strafeDistance, CoralStrafeConstants.MIN_HEIGHT, CoralStrafeConstants.MAX_HEIGHT);
    this.armAngle = armAngle;
    this.strafeDistance = strafeDistance;
    if (Robot.isReal()) {
      // armSetProfiledPID(angleRadians);
    } else if (Robot.isSimulation()) {
      armSetSimPID(armAngle, strafeDistance);
    }
    Logger.recordOutput("Arm/Arm Setpoint", armAngle);
    Logger.recordOutput("Arm/Strafe Setpoint", strafeDistance);
  }

  public void armSetSimPID(double armAngle, double strafeDistance) {
    armIO.setVoltage(
        armPID.calculate(armInputs.armRad, armAngle),
        strafePID.calculate(armInputs.strafeMeters, strafeDistance));
  }

  public void setClaw(boolean claw) {
    armIO.setClaw(claw);
  }

  public Command zeroCommand() {
    return this.run(() -> setArmState(0, strafeDistance));
  }

  public Command oneCommand() {
    return this.run(() -> setArmState(-1, strafeDistance));
  }

  public Command strafeZero() {
    return this.run(() -> setArmState(armAngle, 0));
  }

  public Command strafeOne() {
    return this.run(() -> setArmState(armAngle, 1));
  }

  public Command defaultCommand() {
    return this.run(() -> setArmState(armAngle, strafeDistance));
  }

  public Command openClaw() {
    return this.run(() -> setClaw(true));
  }

  public Command closeClaw() {
    return this.run(() -> setClaw(false));
  }
}

package frc.robot.subsystems.Algae.AlgaePivot;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.AlgaeConstants.AlgaePivot;
import frc.robot.Robot;
import frc.robot.subsystems.Algae.AlgaePivot.AlgaePivotIO.AlgaePivotIOInputs;
import frc.robot.util.EqualsUtil;
import java.util.Set;
import org.littletonrobotics.junction.Logger;

public class AlgaePivotSubsystem extends SubsystemBase {
  private final AlgaePivotIO algaePivotIO;

  private final AlgaePivotIOInputsAutoLogged algaePivotInputs = new AlgaePivotIOInputsAutoLogged();

  private final ProfiledPIDController algaePivotController;
  private final ArmFeedforward algaePivotff;

  private double goalPositionDegrees = 0;
  private double goalPositionRadians = 0;
  private double currentEffort = 0;

  public AlgaePivotSubsystem(AlgaePivotIO algaePivotIO) {
    this.algaePivotIO = algaePivotIO;

    this.algaePivotController =
        new ProfiledPIDController(
            AlgaePivot.Sim.kP, AlgaePivot.Sim.kI, AlgaePivot.Sim.kD, new Constraints(100, 100));
    algaePivotController.enableContinuousInput(-180, 180);

    if (Robot.isSimulation()) {
      this.algaePivotff =
          new ArmFeedforward(AlgaePivot.Sim.kS, AlgaePivot.Sim.kG, AlgaePivot.Sim.kV);
    } else {
      this.algaePivotff =
          new ArmFeedforward(AlgaePivot.Real.kS, AlgaePivot.Real.kG, AlgaePivot.Real.kV);
    }
  }

  public AlgaePivotIOInputs inputs() {
    return algaePivotInputs;
  }

  @Override
  public void periodic() {
    algaePivotIO.updateAlgaePivotInputs(algaePivotInputs);
    Logger.processInputs("AlgaePivot", algaePivotInputs);

    Logger.recordOutput("goalPositionDegrees", goalPositionDegrees);
    Logger.recordOutput("goalPositionRadians", goalPositionRadians);

    Logger.recordOutput("Arm Effort", currentEffort);

    Logger.recordOutput(
        "Error", goalPositionDegrees - Units.radiansToDegrees(algaePivotInputs.currentAngleRad));
  }

  private double calculateFeedForward(double goalRadians) {
    double armfeedforward =
        this.algaePivotff.calculate(
            algaePivotInputs.currentAngleRad, algaePivotInputs.velocityRadPerSec);

    Logger.recordOutput("ArmFF", armfeedforward);

    return armfeedforward;
  }

  private double calculateEffort(double goalRadians) {
    if (DriverStation.isEnabled()) {
      double armEffort =
          this.algaePivotController.calculate(algaePivotInputs.currentAngleRad, goalRadians);

      Logger.recordOutput("ArmPID", armEffort);

      currentEffort = armEffort + calculateFeedForward(goalRadians);

      return currentEffort;
    }

    return 0;
  }

  public Command realSetArmPosition(double armDegrees) {
    // double target = Units.degreesToRadians(armDegrees);
    return new InstantCommand();
    //   return run(() -> algaePivotIO.setProfiledMotionMagic(target, calculateFeedForward(target)))
    //       .until(() -> (boolean) EqualsUtil.epsilonEquals(algaePivotInputs.currentAngleDegrees,
    // armDegrees, 1));
  }

  public Command simSetArmPosition(double armDegrees) {
    return run(() -> algaePivotIO.setVoltage(calculateEffort(Units.degreesToRadians(armDegrees))))
        .until(
            () ->
                (boolean)
                    EqualsUtil.epsilonEquals(
                        Units.radiansToDegrees(algaePivotInputs.currentAngleRad), armDegrees, 1));
  }

  public Command setArmPosition(double armDegrees) {
    return Commands.defer(
        () -> {
          goalPositionDegrees = armDegrees;
          goalPositionRadians = Units.degreesToRadians(armDegrees);

          return new ConditionalCommand(
              realSetArmPosition(armDegrees), simSetArmPosition(armDegrees), () -> Robot.isReal());
        },
        Set.of(this));
  }

  public Command holdArmPosition() {
    return run(
        () ->
            algaePivotIO.setVoltage(calculateEffort(Units.degreesToRadians(goalPositionDegrees))));
  }
}

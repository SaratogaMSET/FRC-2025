package frc.robot.subsystems.AlgaePivot;

// needs to take lower and upper arm as a parameter have a default state, fix stator machine

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.Constants.AlgaePivot;

import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class AlgaePivotSubsystem extends SubsystemBase {
  private final AlgaePivotIO algaePivotIO;

  private final AlgaePivotIOInputsAutoLogged algaePivotInputs = new AlgaePivotIOInputsAutoLogged();

  private final ProfiledPIDController algaePivotController;
  private final ArmFeedforward algaePivotff;

  private AlgaePivotState.InputState algaePivotCurrentState;

  private AlgaePivotState.GoalState goal =
      new AlgaePivotState.GoalState(AlgaePivot.DEFAULT_GOAL_STATE_DEGREES);

  public AlgaePivotSubsystem(AlgaePivotIO algaePivotIO) {
    this.algaePivotIO = algaePivotIO;

    if (Robot.isSimulation()){
      this.algaePivotController =
        new ProfiledPIDController(
            AlgaePivot.Sim.kP, AlgaePivot.Sim.kI, AlgaePivot.Sim.kD, new Constraints(100, 100));
      this.algaePivotff = new ArmFeedforward(AlgaePivot.Sim.kS, AlgaePivot.Sim.kG, AlgaePivot.Sim.kV);
      algaePivotController.enableContinuousInput(-180, 180);
    }
    else{
      this.algaePivotController =
        new ProfiledPIDController(
            AlgaePivot.Real.kP, AlgaePivot.Real.kI, AlgaePivot.Real.kD, new Constraints(100, 100));
      this.algaePivotff = new ArmFeedforward(AlgaePivot.Real.kS, AlgaePivot.Real.kG, AlgaePivot.Real.kV);
      algaePivotController.enableContinuousInput(-180, 180);
    }
    
  }

  double armEffort = 0;

  @Override
  public void periodic() {
    algaePivotIO.updateAlgaePivotInputs(algaePivotInputs);
    Logger.processInputs("AlgaePivot", algaePivotInputs);

    if (DriverStation.isEnabled()) {
      algaePivotCurrentState = this.algaePivotIO.getAlgaePivotState();

      double armEffort =
          this.algaePivotController.calculate(
              Units.degreesToRadians(algaePivotCurrentState.currentAngleDegrees()),
              Units.degreesToRadians(goal.position()));

      double armfeedforward =
          this.algaePivotff.calculate(
              Units.degreesToRadians(algaePivotCurrentState.currentAngleDegrees()),
              Units.degreesToRadians(algaePivotCurrentState.currentVelocityDegreesPerSecond()));

      Logger.recordOutput("ArmPID", armEffort);
      Logger.recordOutput("ArmFF", armfeedforward);
      Logger.recordOutput("Goal", goal);

      armEffort += armfeedforward;
      this.algaePivotIO.setVoltageState(new AlgaePivotState.OutputState(Optional.of(armEffort)));
    }
  }

  public AlgaePivotState.InputState getArmState() {
    return this.algaePivotCurrentState;
  }

  public Command realSetArmPosition(double armDegrees) {
    return new InstantCommand(() -> algaePivotIO.setProfiledMotionMagic(armDegrees, armEffort));
  }

  public Command simSetArmPosition(double armDegrees) {
    return new InstantCommand(() -> this.goal = new AlgaePivotState.GoalState(armDegrees));
  }

  public Command setArmPosition(double armDegrees) {
    return new ConditionalCommand(
      realSetArmPosition(armDegrees), simSetArmPosition(armDegrees), () -> Robot.isReal());
  }
}

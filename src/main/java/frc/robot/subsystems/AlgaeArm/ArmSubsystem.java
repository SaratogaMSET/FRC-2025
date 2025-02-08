package frc.robot.subsystems.AlgaeArm;

// needs to take lower and upper arm as a parameter have a default state, fix stator machine

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Arm;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class ArmSubsystem extends SubsystemBase {
  private final ArmIO armIO;

  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();

  private final ProfiledPIDController armController;
  private final ArmFeedforward armff;

  private ArmState.InputState armCurrentState;

  private ArmState.GoalState goal = new ArmState.GoalState(Arm.DEFAULT_GOAL_STATE_DEGREES);

  public ArmSubsystem(ArmIO armIO) {
    this.armIO = armIO;

    this.armController =
        new ProfiledPIDController(Arm.kP, Arm.kI, Arm.kD, new Constraints(100, 100));
    this.armff = new ArmFeedforward(Arm.kS, Arm.kG, Arm.kV);
    armController.enableContinuousInput(-180, 180);
  }

  @Override
  public void periodic() {
    armIO.updateArmInputs(armInputs);

    if (DriverStation.isEnabled()) {
      armCurrentState = this.armIO.getArmState();

      double armEffort =
          this.armController.calculate(
              Units.degreesToRadians(armCurrentState.currentAngleDegrees()),
              Units.degreesToRadians(goal.position()));

      double armfeedforward =
          this.armff.calculate(
              Units.degreesToRadians(armCurrentState.currentAngleDegrees()),
              Units.degreesToRadians(armCurrentState.currentVelocityDegreesPerSecond()));

      Logger.recordOutput("ArmPID", armEffort);
      Logger.recordOutput("ArmFF", armfeedforward);
      Logger.recordOutput("Goal", goal);

      armEffort += armfeedforward;

      this.armIO.setState(new ArmState.OutputState(Optional.of(armEffort)));
    }
  }

  public ArmState.InputState getArmState() {
    return this.armCurrentState;
  }

  public Command setArmPosition(double armDegrees) {
    return new InstantCommand(() -> this.goal = new ArmState.GoalState(armDegrees));
  }
}

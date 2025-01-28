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
  // private final ArmIO lowerArmIO;
  // private final ArmIO upperArmIO;
  // private final ArmIO handArmIO;
  private final ArmIO armIO;

  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();
  // private final UpperArmIOInputsAutoLogged upperInputs = new UpperArmIOInputsAutoLogged();
  // private final LowerArmIOInputsAutoLogged lowerInputs = new LowerArmIOInputsAutoLogged();
  // private final HandIOInputsAutoLogged handInputs = new HandIOInputsAutoLogged();

  private final ProfiledPIDController armController;
  private final ArmFeedforward armff;
  // private final ProfiledPIDController lowerController;
  // private final ArmFeedforward lowerff;
  // private final ProfiledPIDController upperController;
  // private final ArmFeedforward upperff;
  // private final ProfiledPIDController handController;
  // private final ArmFeedforward handff;

  private ArmState.InputState armCurrentState;
  // private ArmState.InputState.lowerInputState lowerCurrentState;
  // private ArmState.InputState.upperInputState upperCurrentState;
  // private ArmState.InputState.handInputState handCurrentState;

  // private ArmState.GoalState goal =
  //     new ArmState.GoalState(
  //         LowerArm.DEFAULT_GOAL_STATE_DEGREES,
  //         UpperArm.DEFAULT_GOAL_STATE_DEGREES,
  //         Hand.DEFAULT_GOAL_STATE_DEGREE);

  private ArmState.GoalState goal = new ArmState.GoalState(Arm.DEFAULT_GOAL_STATE_DEGREES);

  public ArmSubsystem(ArmIO armIO) {
    // ArmIO lowerArmIO, ArmIO upperArmIO, ArmIO handArmIO) {
    this.armIO = armIO;
    // this.lowerArmIO = lowerArmIO;
    // this.upperArmIO = upperArmIO;
    // this.handArmIO = handArmIO;

    this.armController = new ProfiledPIDController(0.15, 0, 0, new Constraints(100, 100));
    this.armff = new ArmFeedforward(0.0, 0, 0);
    armController.enableContinuousInput(-180, 180);

    // this.lowerController = new ProfiledPIDController(0.15, 0, 0, new Constraints(100, 100));
    // this.lowerff = new ArmFeedforward(0.0, 0, 0);
    // lowerController.enableContinuousInput(-180, 180);

    // this.upperController = new ProfiledPIDController(0.15, 0, 0, new Constraints(100, 100));
    // this.upperff = new ArmFeedforward(0.0, 0, 0);
    // upperController.enableContinuousInput(-180, 180);

    // this.handController = new ProfiledPIDController(0.15, 0, 0, new Constraints(100, 100));
    // this.handff = new ArmFeedforward(0.0, 0, 0);
    // handController.enableContinuousInput(-180, 180);
  }

  @Override
  public void periodic() {
    armIO.updateArmInputs(armInputs);
    // lowerArmIO.updateLowerArmInputs(lowerInputs);
    // upperArmIO.updateUpperArmInputs(upperInputs); // Update for not triple joint
    // handArmIO.updateHandInputs(handInputs);

    if (DriverStation.isEnabled()) {
      armCurrentState = this.armIO.getArmState();
      // lowerCurrentState = this.lowerArmIO.getLowerState();
      // upperCurrentState = this.upperArmIO.getUpperState();
      // handCurrentState = this.handArmIO.getHandState();

      double armEffort =
          this.armController.calculate(armCurrentState.currentAngleDegrees(), goal.position());

      double armfeedforward =
          this.armff.calculate(
              Units.degreesToRadians(armCurrentState.currentAngleDegrees()),
              Units.degreesToRadians(armCurrentState.currentVelocityDegreesPerSecond()));

      // double lowerEffort =
      //     this.lowerController.calculate(
      //         lowerCurrentState.lowerCurrentAngleDegrees(), goal.lowerPosition());

      // double lowerfeedforward =
      //     this.lowerff.calculate(
      //         Units.degreesToRadians(lowerCurrentState.lowerCurrentAngleDegrees()),
      //         Units.degreesToRadians(lowerCurrentState.lowerCurrentVelocityDegreesPerSecond()));

      // double upperEffort =
      //     this.upperController.calculate(
      //         upperCurrentState.upperCurrentAngleDegrees(), goal.upperPosition());

      // double upperfeedforward =
      //     this.upperff.calculate(
      //         Units.degreesToRadians(
      //             upperCurrentState.upperCurrentAngleDegrees()
      //                 + lowerCurrentState.lowerCurrentAngleDegrees()),
      //         Units.degreesToRadians(upperCurrentState.upperCurrentVelocityDegreesPerSecond()));

      // double handEffort =
      //     this.handController.calculate(
      //         handCurrentState.handCurrentAngleDegrees(), goal.handPosition());

      // double handfeedforward =
      //     this.handff.calculate(
      //         Units.degreesToRadians(
      //             handCurrentState.handCurrentAngleDegrees()
      //                 + upperCurrentState.upperCurrentAngleDegrees()
      //                 + lowerCurrentState.lowerCurrentAngleDegrees()),
      //         Units.degreesToRadians(handCurrentState.handCurrentVelocityDegreesPerSecond()));

      // Logger.recordOutput("UpperPID", upperEffort);
      // Logger.recordOutput("UpperFF", upperfeedforward);
      // Logger.recordOutput("LowerPID", lowerEffort);
      // Logger.recordOutput("LowerFF", lowerfeedforward);
      // Logger.recordOutput("HandPID", handEffort);
      // Logger.recordOutput("HandFF", handfeedforward);
      Logger.recordOutput("ArmPID", armEffort);
      Logger.recordOutput("ArmFF", armfeedforward);
      Logger.recordOutput("Goal", goal);

      armEffort += armfeedforward;
      // lowerEffort += lowerfeedforward;
      // upperEffort += upperfeedforward;
      // handEffort += handfeedforward;

      this.armIO.setState(new ArmState.OutputState(Optional.of(armEffort)));
      // this.lowerArmIO.setState(
      //     new ArmState.OutputState(
      //         Optional.of(lowerEffort), Optional.of(upperEffort), Optional.of(handEffort)));
      // this.upperArmIO.setState(
      //     new ArmState.OutputState(
      //         Optional.of(lowerEffort), Optional.of(upperEffort), Optional.of(handEffort)));
      // this.handArmIO.setState(
      //     new ArmState.OutputState(
      //         Optional.of(lowerEffort), Optional.of(upperEffort), Optional.of(handEffort)));
    }
  }

  public ArmState.InputState getArmState() {
    return this.armCurrentState;
  }

  // public ArmState.InputState.lowerInputState getLowerState() {
  //   return this.lowerCurrentState;
  // }

  // public ArmState.InputState.upperInputState getUpperState() {
  //   return this.upperCurrentState;
  // }

  // public ArmState.InputState.handInputState getHandState() {
  //   return this.handCurrentState;
  // }

  public Command setArmPosition(double armDegrees) {
    // double lowerDegrees, double upperDegrees, double handDegrees) {
    return new InstantCommand(() -> this.goal = new ArmState.GoalState(armDegrees));
    // lowerDegrees, upperDegrees, handDegrees));
  }
}

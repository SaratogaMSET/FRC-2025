package frc.robot.subsystems.AlgaeClaw;

// import java.util.Optional;

// import org.littletonrobotics.junction.Logger;
// import edu.wpi.first.math.controller.PIDController;
// import edu.wpi.first.math.controller.SimpleMotorFeedforward;
// import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
// import edu.wpi.first.math.util.Units;
// import edu.wpi.first.wpilibj.DriverStation;
// import edu.wpi.first.wpilibj2.command.Command;
// import edu.wpi.first.wpilibj2.command.InstantCommand;
// import edu.wpi.first.wpilibj2.command.SubsystemBase;
// import frc.robot.Constants.Claw;

// public class ClawSubsystem extends SubsystemBase {
//     private final ClawIO clawIO;

//     private final PIDController clawPID;
//     private final SimpleMotorFeedforward clawff;
    
//     private ClawStates.InputState clawCurrentState;

//     private ClawStates.GoalState goal =
//         new ClawStates.GoalState(
//             0,
//             false,
//             false);

//   public ClawSubsystem(ClawIO clawIO) {
//     this.clawIO = clawIO;

//     this.clawPID = new PIDController(Claw.Sim.kP, Claw.Sim.ki, Claw.Sim.kD);
//     this.clawff =  new SimpleMotorFeedforward(Claw.Sim.kF, Claw.Sim.kV, Claw.Sim.kA);
//   }

//   @Override
//   public void periodic() {
//     if (DriverStation.isEnabled()) {
//       clawCurrentState = this.clawIO.getState();

//       double effort =
//           this.clawPID.calculate(
//               clawCurrentState.clawCurrentAngleDegrees(), goal.lowerPosition());

//       double feedforward =
//           this.lowerff.calculate(
//               Units.degreesToRadians(lowerCurrentState.lowerCurrentAngleDegrees()),
//               Units.degreesToRadians(lowerCurrentState.lowerCurrentVelocityDegreesPerSecond()));


//       Logger.recordOutput("ClawPID", effort);
//       Logger.recordOutput("ClawFF", feedforward);
//       Logger.recordOutput("Goal", goal);

//       effort += feedforward;

//       this.clawIO.setState(
//           new ClawStates.OutputState(
//               Optional.of(effort)));
//     }
//   }


//   public ClawStates.InputState getClawState() {
//     return this.clawCurrentState;
//   }

//   public Command setClawVelocity(double lowerDegrees, double upperDegrees, double handDegrees) {
//     return new InstantCommand(
//         () -> this.goal = new ArmState.GoalState(lowerDegrees, upperDegrees, handDegrees));
//   }
// }

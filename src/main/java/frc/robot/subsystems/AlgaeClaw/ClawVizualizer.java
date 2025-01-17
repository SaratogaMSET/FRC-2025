// package frc.robot.subsystems.AlgaeClaw;

// import edu.wpi.first.math.util.Units;
// import org.littletonrobotics.junction.Logger;
// import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;

// public class ClawVizualizer {
//   private final LoggedMechanism2d panel;

//   private final ClawSubsystem clawSubsystem;

//   public ClawVizualizer(ClawSubsystem clawS) {
//     this.clawSubsystem = clawS;

//     this.panel = new LoggedMechanism2d(Units.inchesToMeters(100), Units.inchesToMeters(100));
//   }

//   public void periodic() {
//     ClawStates.InputState clawCurrentState = clawSubsystem.getClawState();

//     // if (clawCurrentState != null) {
//     //   this.claw.set();
//     //   Logger.recordOutput("Claw RPM", clawCurrentState.currentRPM());
//     // }

//     Logger.recordOutput("Robot Simulation", panel);
//   }
// }

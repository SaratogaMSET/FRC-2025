// package frc.robot.subsystems.Claw;

// import edu.wpi.first.math.system.plant.DCMotor;
// import edu.wpi.first.math.system.plant.LinearSystemId;
// import edu.wpi.first.math.util.Units;
// import edu.wpi.first.wpilibj.simulation.FlywheelSim;
// import frc.robot.Constants.Arm.LowerArm;
// import frc.robot.Constants.Claw;
// import frc.robot.subsystems.Claw.ClawStates.InputState;
// import frc.robot.subsystems.Claw.ClawStates.OutputState;

// public class ClawIOSim implements ClawIO {
//     private final FlywheelSim clawFlywheelLeft =
//       new FlywheelSim(
//         LinearSystemId.createFlywheelSystem(new DCMotor(), Claw.clawMOI, Claw.clawGearing),
//         Claw.clawGearing,
//         0
//         );
      
//     private final FlywheelSim clawFlywheelRight =
//       new FlywheelSim(DCMotor.getFalcon500(1),
//        Claw.clawGearing, 
//        Claw.clawMOI
//        );

//     @Override
//     public InputState getState() {
      
//     }

//     @Override
//     public void setState(OutputState output) {
      
//     }
 
  

// }
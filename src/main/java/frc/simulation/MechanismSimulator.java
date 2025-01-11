package frc.simulation;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.Constants.Arm.LowerArm;
import frc.robot.Constants.Arm.UpperArm;
import frc.robot.Constants.Arm;
import frc.robot.subsystems.Arm.ArmState;
import frc.robot.subsystems.Arm.ArmSubsystem;

public class MechanismSimulator {
    private final LoggedMechanism2d panel;
    private final LoggedMechanismRoot2d root;
    private final LoggedMechanismLigament2d lowerArm;
    private final LoggedMechanismLigament2d arm;

    private final ArmSubsystem armSubsystem;

    public MechanismSimulator (ArmSubsystem armS) {
        this.armSubsystem = armS;

        this.panel = new LoggedMechanism2d(Units.inchesToMeters(100), Units.inchesToMeters(100));
        this.root = panel.getRoot("arm", Units.inchesToMeters(Arm.rootXInches), Units.inchesToMeters(Arm.rootYInches));
        this.lowerArm = root.append(
            new LoggedMechanismLigament2d("lowerArm", Units.inchesToMeters(LowerArm.legnth), LowerArm.startingAngleDegrees, 6, new Color8Bit(Color.kYellow))
        );
        this.arm = lowerArm.append(
            new LoggedMechanismLigament2d("UpperArm", Units.inchesToMeters(UpperArm.legnth), UpperArm.startingAngleDegrees, 6, new Color8Bit(Color.kAzure))
        );
    }

    public void periodic() {
        ArmState.InputState.lowerInputState lowerCurrentState = armSubsystem.getLowerState();
        ArmState.InputState.upperInputState upperCurrentState = armSubsystem.getUpperState();

        if (lowerCurrentState != null){
            this.lowerArm.setAngle(lowerCurrentState.lowerCurrentAngleDegrees());
        }
         if (upperCurrentState != null){
            this.arm.setAngle(upperCurrentState.upperCurrentAngleDegrees());
        }

        Logger.recordOutput("Robot Simulation", panel);
    }
}

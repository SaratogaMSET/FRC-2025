package frc.robot.subsystems.AlgaeArm;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.Constants.Arm;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class ArmVizualizer {
  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d arm;

  private final ArmSubsystem armSubsystem;

  public ArmVizualizer(ArmSubsystem armS) {
    this.armSubsystem = armS;

    this.panel = new LoggedMechanism2d(Units.inchesToMeters(100), Units.inchesToMeters(100));
    this.root =
        panel.getRoot(
            "arm",
            Units.inchesToMeters(Arm.ROOT_X_INCHES),
            Units.inchesToMeters(Arm.ROOT_Y_INCHES));
    this.arm =
        root.append(
            new LoggedMechanismLigament2d(
                "arm",
                Units.inchesToMeters(Arm.LEGNTH),
                Arm.STARTING_ANGLE_RADIANS,
                6,
                new Color8Bit(Color.kYellow)));
  }

  public void periodic() {
    ArmState.InputState armCurrentState = armSubsystem.getArmState();

    if (armCurrentState != null) {
      this.arm.setAngle(armCurrentState.currentAngleRadians());
      Logger.recordOutput("armAngle", armCurrentState.currentAngleRadians());
    }

    Logger.recordOutput("Arm Simulation", panel);
  }
}

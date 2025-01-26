package frc.robot.subsystems.Arm;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.Constants.CoralArmConstants;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class ArmVisualizer {
  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d strafe;
  private final LoggedMechanismLigament2d arm;

  private final Arm coralArm;

  public ArmVisualizer(Arm coralArm) {
    this.coralArm = coralArm;

    this.panel = new LoggedMechanism2d(Units.inchesToMeters(100), Units.inchesToMeters(100));
    this.root = panel.getRoot("root", 1, 1);
    this.strafe =
        root.append(
            new LoggedMechanismLigament2d("strafe", 0, 0, 10, new Color8Bit(Color.kSkyBlue)));
    this.arm = strafe.append(new LoggedMechanismLigament2d("arm", CoralArmConstants.ARM_LENGTH, 0));
  }

  public void periodic() {
    strafe.setLength(coralArm.getStrafePosMeters());
    arm.setAngle(Units.radiansToDegrees(coralArm.getArmPosRads()));
    Logger.recordOutput("Coral Arm Simulation", panel);
  }
}

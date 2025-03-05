package frc.robot.subsystems.Coral;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.RobotState;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class ArmVisualizer {

  private final String logKey;

  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d strafe;
  private final LoggedMechanismLigament2d arm;

  private final DoubleSupplier strafePosMetersSupplier;
  private final DoubleSupplier coralArmRadiansSupplier;

  public ArmVisualizer(String logKey, Color8Bit colorOverride, DoubleSupplier strafePosMetersSupplier, DoubleSupplier coralArmRadiansSupplier) {
    this.logKey = logKey;
    this.panel = new LoggedMechanism2d(4, 4);
    this.root = panel.getRoot("root", 2, 2); // TODO: change to physical constants
    this.strafe =
        root.append(
            new LoggedMechanismLigament2d(
                "strafe",
                0,
                0,
                10,
                colorOverride != null ? colorOverride : new Color8Bit(Color.kSkyBlue)));
    this.arm =
        strafe.append(
            new LoggedMechanismLigament2d(
                "arm",
                CoralArmConstants.ARM_LENGTH,
                0,
                10,
                colorOverride != null ? colorOverride : new Color8Bit(Color.kAntiqueWhite)));
    Logger.recordOutput("Mechanism2d/" + logKey, panel);
    this.strafePosMetersSupplier = strafePosMetersSupplier;
    this.coralArmRadiansSupplier = coralArmRadiansSupplier;
  }

  public void update() {
    double strafePosMeters = RobotState.getInstance().getStrafePosMeters();
    double coralArmRadians = Units.degreesToRadians(180) - RobotState.getInstance().getArmAngleRads();
    strafe.setLength(strafePosMeters); //
    arm.setAngle(Units.radiansToDegrees(coralArmRadians)); // In degrees!
    Logger.recordOutput("Mechanism2d/" + logKey, panel);

    /* change to elevator height + constant */
    Pose3d strafePose =
        new Pose3d(
            0,
            strafePosMeters,
            Units.inchesToMeters(20),
            new Rotation3d()); // TODO: change to physical constants
    Pose3d armPose =
        strafePose.transformBy(
            new Transform3d(new Translation3d(0, 0, 0), new Rotation3d(0, -coralArmRadians, 0)));

    Logger.recordOutput("Mechanism3d/" + logKey, strafePose, armPose);
  }
}

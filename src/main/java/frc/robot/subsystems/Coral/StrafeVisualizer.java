package frc.robot.subsystems.Coral;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class StrafeVisualizer {
  private final String logKey;

  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d strafe;

  public StrafeVisualizer(String logKey, Color8Bit colorOverride) {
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

    Logger.recordOutput("Mechanism2d/" + logKey, panel);
  }

  public void update(double strafePosMeters) {

    strafe.setLength(strafePosMeters);
    Logger.recordOutput("Mechanism2d/" + logKey, panel);

    /* change to elevator height + constant */
    Pose3d strafePose =
        new Pose3d(
            0,
            strafePosMeters,
            Units.inchesToMeters(20),
            new Rotation3d()); // TODO: change to physical constants

    Logger.recordOutput("Mechanism3d/" + logKey, strafePose);
  }
}

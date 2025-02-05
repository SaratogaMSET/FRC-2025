package frc.robot.subsystems.Elevator;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class ElevatorVisualizer {
  private final String logKey;

  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d elevator;

  public ElevatorVisualizer(String logKey, Color8Bit colorOverride) {
    this.logKey = logKey;
    this.panel = new LoggedMechanism2d(4, 4);
    this.root = panel.getRoot("root", 2, 1); // TODO: change to physical constants

    this.elevator =
        root.append(
            new LoggedMechanismLigament2d(
                "elevator",
                0,
                90,
                10,
                colorOverride != null ? colorOverride : new Color8Bit(Color.kCrimson)));
  }

  public void update(double elevatorPosMeters) {
    elevator.setLength(elevatorPosMeters);
    Logger.recordOutput("Mechanism2d/" + logKey, panel);

    /* change to elevator height + constant */
    Pose3d elevatorPose =
        new Pose3d(0, 0, elevatorPosMeters, new Rotation3d()); // TODO: change to physical constants

    Logger.recordOutput("Mechanism3d/" + logKey, elevatorPose);
  }
}

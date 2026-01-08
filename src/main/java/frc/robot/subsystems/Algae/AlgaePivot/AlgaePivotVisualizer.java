package frc.robot.subsystems.Algae.AlgaePivot;

import edu.wpi.first.math.util.Units;
import frc.robot.Constants.AlgaeConstants.AlgaePivot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class AlgaePivotVisualizer {
  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d algaePivot;
  private final AlgaePivotSubsystem algaePivotSubsystem;

  public AlgaePivotVisualizer(AlgaePivotSubsystem algaePivot) {
    this.algaePivotSubsystem = algaePivot;
    this.panel = new LoggedMechanism2d(4, 4);
    this.root =
        panel.getRoot(
            "algaePivot",
            Units.inchesToMeters(AlgaePivot.ROOT_X_INCHES),
            Units.inchesToMeters(AlgaePivot.ROOT_Y_INCHES));
    this.algaePivot =
        root.append(
            new LoggedMechanismLigament2d(
                "algaePivot", Units.inchesToMeters(AlgaePivot.LENGTH), 0));
  }

  public void periodic() {
    double algaePivotCurrentAngleDegrees =
        Units.radiansToDegrees(algaePivotSubsystem.inputs().currentAngleRad);

    this.algaePivot.setAngle(algaePivotCurrentAngleDegrees);
    Logger.recordOutput("algaePivotAngleDegrees", algaePivotCurrentAngleDegrees);

    Logger.recordOutput("AlgaePivot Simulation", panel);
  }
}

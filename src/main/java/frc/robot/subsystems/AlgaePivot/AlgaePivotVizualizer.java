package frc.robot.subsystems.AlgaePivot;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.Constants.AlgaePivot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class AlgaePivotVizualizer {
  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d algaePivot;

  private final AlgaePivotSubsystem algaePivotSubsystemSubsystem;

  public AlgaePivotVizualizer(AlgaePivotSubsystem algaePivotS) {
    this.algaePivotSubsystemSubsystem = algaePivotS;

    this.panel = new LoggedMechanism2d(4, 4);
    this.root =
        panel.getRoot(
            "algaePivot",
            Units.inchesToMeters(AlgaePivot.ROOT_X_INCHES),
            Units.inchesToMeters(AlgaePivot.ROOT_Y_INCHES));
    this.algaePivot =
        root.append(
            new LoggedMechanismLigament2d(
                "algaePivot",
                Units.inchesToMeters(AlgaePivot.LEGNTH),
                AlgaePivot.STARTING_ANGLE_DEGREES,
                6,
                new Color8Bit(Color.kYellow)));
  }

  public void periodic() {
    AlgaePivotState.InputState algaePivotCurrentState = algaePivotSubsystemSubsystem.getArmState();

    if (algaePivotCurrentState != null) {
      this.algaePivot.setAngle(algaePivotCurrentState.currentAngleDegrees());
      Logger.recordOutput("algaePivotAngle", algaePivotCurrentState.currentAngleDegrees());
    }

    Logger.recordOutput("AlgaePivot Simulation", panel);
  }
}

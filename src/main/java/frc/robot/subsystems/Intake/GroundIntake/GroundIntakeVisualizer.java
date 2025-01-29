package frc.robot.subsystems.Intake.GroundIntake;

import edu.wpi.first.math.util.Units;
import frc.robot.Constants.GroundIntakeConstants;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class GroundIntakeVisualizer {
  private final GroundIntake groundIntake;
  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d arm;

  public GroundIntakeVisualizer(GroundIntake groundIntake) {
    this.groundIntake = groundIntake;
    this.panel = new LoggedMechanism2d(3, 3);
    this.root = panel.getRoot("Root", 1, 1);
    this.arm =
        root.append(
            new LoggedMechanismLigament2d("GroundIntake", GroundIntakeConstants.ARM_LENGTH, 0));
  }

  public void periodic() {
    arm.setAngle(Units.radiansToDegrees(groundIntake.getAngleRads()));
    Logger.recordOutput("Ground Intake Simulation", panel);
  }
}

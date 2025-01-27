package frc.robot.subsystems.Hang;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class HangVisualizer {
  private final LoggedMechanism2d mechanism; // whole hanf mechanism
  private final LoggedMechanismRoot2d mechanismRoot; // the base of mechanism
  private final LoggedMechanismLigament2d hangLigament; // hang joint
  private final LoggedMechanism2d panel;

  DoubleSupplier hangAngle;

  public HangVisualizer(DoubleSupplier hangAngle) {
    this.hangAngle = hangAngle;
    this.panel = new LoggedMechanism2d(Units.inchesToMeters(100), Units.inchesToMeters(100));

    mechanism =
        new LoggedMechanism2d(
            4,
            3,
            new Color8Bit(
                Color.kPurple)); // new mechanism for shooter (turret, pivot) (width, height, color)
    mechanismRoot = mechanism.getRoot("SuperStructure", 2, 2); // set pivot point for mechanism
    hangLigament =
        mechanismRoot.append(
            new LoggedMechanismLigament2d(
                "Hang Arm",
                1.0,
                90,
                6,
                new Color8Bit(Color.kHotPink))); // hang arm is attached to the base (root)
  }

  public void updateSim() {
    double hangAngle = this.hangAngle.getAsDouble();

<<<<<<< Updated upstream
    hangLigament.setAngle(Units.degreesToRadians(hangAngle)); // sets angle of pivot to pivot angle
=======
    hangLigament.setAngle(Units.radiansToDegrees(hangAngle)); // sets angle of pivot to pivot angle
>>>>>>> Stashed changes

    var hangPose = // pose 3d with 0,0 is x,y coordinate
        new Pose3d(
            0,
            0.0,
            Units.inchesToMeters(10), // height between root to hang
            new Rotation3d(0.0, 0.0, Math.toRadians(hangAngle)));

    Logger.recordOutput("Mech3d", mechanism);
    Logger.recordOutput("HangPose", hangPose);
  }
}

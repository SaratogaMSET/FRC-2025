package frc.robot.subsystems.Intake;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.Constants.GroundIntakeConstants;
import frc.robot.subsystems.Intake.Roller.Roller;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class GroundIntakeVisualizer {

  private final String logKey;
  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d arm;
  private final LoggedMechanismLigament2d feederRoller;

  public GroundIntakeVisualizer(String logKey, Color8Bit colorOverride) {
    this.logKey = logKey;
    this.panel = new LoggedMechanism2d(4, 4); // 4 meters by 4 meters.
    this.root = panel.getRoot("Root", 3, 1);
    this.arm =
        root.append(
            new LoggedMechanismLigament2d(
                "GroundIntake",
                GroundIntakeConstants.ARM_LENGTH,
                0.0,
                10.0,
                colorOverride != null ? colorOverride : new Color8Bit(Color.kSkyBlue)));

    /* Imagine these as sweeping out the radius of the motor */
    this.feederRoller =
        root.append(
            new LoggedMechanismLigament2d(
                "FeederRoller",
                Roller.FEEDER_ROLLER_DIAMETER_METERS / 2,
                0,
                5,
                new Color8Bit(Color.kWhite)));
  }

  /* Gets called inside Ground Intake Periodic Right Now. To be changed later */
  public void update(
      double groundIntakeAngleRads, double intakeRollerRadsPerSec, double feederRollerRadsPerSec) {
    arm.setAngle(Units.radiansToDegrees(groundIntakeAngleRads));
    feederRoller.setAngle(
        feederRoller.getAngle()
            + Units.radiansToDegrees(feederRollerRadsPerSec) * TimedRobot.kDefaultPeriod);
    Logger.recordOutput("Mechanism2d/" + logKey, panel);
  }
}

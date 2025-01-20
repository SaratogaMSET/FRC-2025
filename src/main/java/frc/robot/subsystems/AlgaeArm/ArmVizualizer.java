package frc.robot.subsystems.AlgaeArm;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.Constants.Arm;
import frc.robot.Constants.Arm.Hand;
import frc.robot.Constants.Arm.LowerArm;
import frc.robot.Constants.Arm.UpperArm;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class ArmVizualizer {
  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d lowerArm;
  private final LoggedMechanismLigament2d upperArm;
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
    this.lowerArm =
        root.append(
            new LoggedMechanismLigament2d(
                "lowerArm",
                Units.inchesToMeters(LowerArm.LEGNTH),
                LowerArm.STARTING_ANGLE_DEGREES,
                6,
                new Color8Bit(Color.kYellow)));
    this.upperArm =
        lowerArm.append(
            new LoggedMechanismLigament2d(
                "UpperArm",
                Units.inchesToMeters(UpperArm.LEGNTH),
                UpperArm.STARTING_ANGLE_DEGREES,
                6,
                new Color8Bit(Color.kAzure)));
    this.arm =
        upperArm.append(
            new LoggedMechanismLigament2d(
                "Hand",
                Units.inchesToMeters(Hand.LENGTH),
                Hand.STARTING_ANGLE_DEGREES,
                6,
                new Color8Bit(Color.kHotPink)));
  }

  public void periodic() {
    ArmState.InputState.lowerInputState lowerCurrentState = armSubsystem.getLowerState();
    ArmState.InputState.upperInputState upperCurrentState = armSubsystem.getUpperState();
    ArmState.InputState.handInputState handCurrentState = armSubsystem.getHandState();

    if (lowerCurrentState != null) {
      this.lowerArm.setAngle(lowerCurrentState.lowerCurrentAngleDegrees());
      Logger.recordOutput("lowerArmAngle", lowerCurrentState.lowerCurrentAngleDegrees());
    }

    if (upperCurrentState != null) {
      this.arm.setAngle(upperCurrentState.upperCurrentAngleDegrees());
      Logger.recordOutput("upperArmAngle", upperCurrentState.upperCurrentAngleDegrees());
    }

    if (handCurrentState != null) {
      this.arm.setAngle(handCurrentState.handCurrentAngleDegrees());
      Logger.recordOutput("handArmAngle", handCurrentState.handCurrentAngleDegrees());
    }

    Logger.recordOutput("Robot Simulation", panel);
  }
}

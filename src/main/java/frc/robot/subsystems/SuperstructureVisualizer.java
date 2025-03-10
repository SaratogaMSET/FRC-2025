package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CoralConstants.CoralArmConstants;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class SuperstructureVisualizer extends SubsystemBase {
  private final String logKey;

  private final LoggedMechanism2d panel;
  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d elevator;
  private final LoggedMechanismLigament2d strafe;
  private final LoggedMechanismLigament2d arm;

  // Added cached state variables
  private double elevatorHeightMeters;
  private double strafePosMeters;
  private double armAngleRadians;
  private double groundIntakeRadians;

  // Added setpoint values
  private double elevatorSetpointMeters;
  private double strafeSetpointMeters;
  private double armSetpointRadians;
  private double groundIntakeSetpointRadians;

  public SuperstructureVisualizer(String logKey, Color8Bit colorOverride) { // Not updated Color8Bit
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
    this.strafe =
        elevator.append(
            new LoggedMechanismLigament2d(
                "strafe",
                0,
                -90,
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
  }

  @Override
  public void periodic() {
    // Update cached state variables
    elevatorHeightMeters = RobotState.getInstance().getElevatorHeightMeters();
    strafePosMeters = RobotState.getInstance().getStrafePosMeters();
    armAngleRadians = Units.degreesToRadians(180) - RobotState.getInstance().getArmAngleRads();
    groundIntakeRadians = RobotState.getInstance().getGroundIntakeRads();

    // Update setpoint values
    elevatorSetpointMeters = RobotState.getInstance().getElevatorSetpointMeters();
    strafeSetpointMeters = RobotState.getInstance().getStrafeSetpointMeters();
    armSetpointRadians =
        Units.degreesToRadians(180) - RobotState.getInstance().getArmSetpointRadians();
    groundIntakeSetpointRadians = RobotState.getInstance().getGroundIntakeSetpointRadians();
  }

  public void update(double elevatorHeightMeters, double strafePosMeters, double armAngleRadians) {
    // Use cached values to update visualizer
    elevator.setLength(elevatorHeightMeters);
    strafe.setLength(strafePosMeters);
    arm.setAngle(180 - Units.radiansToDegrees(armAngleRadians));

    Logger.recordOutput("Mechanism2d/" + logKey, panel);

    /* change to elevator height + constant */

    Pose3d elevatorPose =
        new Pose3d(
            0,
            0,
            elevatorHeightMeters,
            new Rotation3d()); // TODO: Add Initial carriage height here.

    Pose3d strafePose =
        elevatorPose.transformBy(
            new Transform3d(
                0,
                strafePosMeters,
                0.7,
                new Rotation3d())); // TODO: Add Initial carriage height here. Change to physical
    // constants

    Pose3d armPose =
        strafePose.transformBy(
            new Transform3d(
                new Translation3d(0, 0, 0),
                new Rotation3d(0, -armAngleRadians, Units.degreesToRadians(180))));

    Logger.recordOutput(
        "Mechanism3d/" + logKey,
        new Pose3d(new Translation3d(), new Rotation3d(0, groundIntakeRadians, 0)),
        elevatorPose,
        strafePose,
        armPose,
        new Pose3d());
  }
}

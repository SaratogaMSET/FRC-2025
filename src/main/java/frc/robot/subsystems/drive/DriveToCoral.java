package frc.robot.subsystems.drive;

import java.util.Optional;
import java.util.function.BooleanSupplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import static frc.robot.LimelightHelpers.setPipelineIndex;
import static frc.robot.commands.Autos.AutoPathHelper.intake;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.Vision.Vision2;

public class DriveToCoral {
  public static Pose2d currentCoralPose;

  public static Command run(Vision2 vision, Drive swerve) {
    BooleanSupplier hasCoral = () -> getCurrentCoralPose(vision) != null;
    return Commands.sequence(
        new InstantCommand(() -> setPipelineIndex("limelight-b", 0)),
        Commands.waitUntil(hasCoral).withTimeout(1),
        Commands.either(
            new DriveToPose(swerve, () -> getCurrentCoralPose(vision), () -> true, 0.07, 5.0)
                .andThen(intake())
                .andThen(new InstantCommand(() -> setPipelineIndex("limelight-b", 1)))
                .andThen(new InstantCommand(() -> currentCoralPose = null)),
            new InstantCommand(() -> setPipelineIndex("limelight-b", 1)),
            hasCoral));
  }

  public static Pose2d getCurrentCoralPose(Vision2 vision) {
    Optional<Pose3d> coral = vision.coralPose3d();
    if (coral.isPresent()) {
      currentCoralPose = new Pose2d(coral.get().toPose2d().getTranslation(), new Rotation2d(Math.PI - 2.33));
    }
    return currentCoralPose;
  }
}

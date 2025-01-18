package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ScheduleCommand;
import frc.robot.FieldConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.Supplier;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;

public class AlgaeVisualizer {
  private static final Translation3d blueBarge = FieldConstants.Barge.blueBarge;
  private static final Translation3d redBarge = FieldConstants.Barge.redBarge;
  private static final Transform3d launcherTransform =
      new Transform3d(0.35, 0, 0.8, new Rotation3d(0.0, Units.degreesToRadians(-55.0), 0.0));
  private static final double shotSpeed = 5.0; // Meters per sec
  private static Supplier<Pose2d> robotPoseSupplier = () -> new Pose2d();

  private static final List<Translation2d> algae = new ArrayList<>();
  private static boolean hasAlgae = false;

  public static void setRobotPoseSupplier(Supplier<Pose2d> supplier) {
    robotPoseSupplier = supplier;
  }

  public static boolean hasAlgae() {
    return hasAlgae;
  }

  /** Show all staged notes for alliance */
  public static void showAutoNotes() {
    if (algae.isEmpty()) {
      Logger.recordOutput("AlgaeVisualizer/StagedAlgae", new Pose3d[] {});
    }
    // Show auto notes
    Stream<Translation2d> presentAlgae = algae.stream().filter(Objects::nonNull);
    Logger.recordOutput(
        "AlgaeVisualizer/StagedAlgae",
        presentAlgae
            .map(
                translation ->
                    new Pose3d(
                        translation.getX(),
                        translation.getY(),
                        Units.inchesToMeters(1.0),
                        new Rotation3d()))
            .toArray(Pose3d[]::new)); // 3d Poses for Visualization on 3d Field
  }

  public static void clearAlgae() {
    algae.clear();
  }

  static Translation2d temp;

  public static void checker() {
    for (int x = 0; x < algae.size(); x++) {
      if (temp.equals(algae.get(x))) {
        temp =
            new Pose3d(Math.random() * 11, Math.random() * 11, 0, new Rotation3d())
                .getTranslation()
                .toTranslation2d();
      }
    }
  }

  public static void resetAutoNotes() {
    clearAlgae();
    for (int i = 5; i >= 0; i--) {
      for (int x = 0; x < algae.size(); x++) {
        if (temp.equals(algae.get(x))) {
          temp =
              new Pose3d(Math.random() * 11, Math.random() * 11, 0, new Rotation3d())
                  .getTranslation()
                  .toTranslation2d();
          checker();
        }
      }
      algae.add(temp);
    }
  }

  public static void takeAlgae(int intakedAlgae) {
    algae.set(intakedAlgae, null);
    hasAlgae = true;
  }

  public static void takeAlgae() {
    for (int i = 0; i < algae.size(); i++) {
      if (algae.get(i) != null
          && algae.get(i).getDistance(robotPoseSupplier.get().getTranslation()) < 0.4) {
        takeAlgae(i);
        hasAlgae = true;
        break;
      }
    }
  }

  public static void ejectAlgae() {
    hasAlgae = false;
  }

  public static Command shoot() {
    return new ScheduleCommand( // Branch off and exit immediately
        Commands.defer(
                () -> {
                  final Pose3d startPose =
                      new Pose3d(robotPoseSupplier.get()).transformBy(launcherTransform);
                  final boolean isRed =
                      DriverStation.getAlliance().isPresent()
                          && DriverStation.getAlliance().get().equals(Alliance.Red);
                  final Pose3d endPose =
                      new Pose3d(isRed ? redBarge : blueBarge, startPose.getRotation());

                  final double duration =
                      startPose.getTranslation().getDistance(endPose.getTranslation()) / shotSpeed;
                  final Timer timer = new Timer();
                  timer.start();
                  return Commands.run(
                          () -> {
                            Logger.recordOutput(
                                "AlgaeVisualizer",
                                new Pose3d[] {
                                  startPose.interpolate(endPose, timer.get() / duration)
                                });
                          })
                      .until(() -> timer.hasElapsed(duration))
                      .finallyDo(
                          () -> {
                            Logger.recordOutput("AlgaeVisualizer", new Pose3d[] {});
                          });
                },
                Set.of())
            .ignoringDisable(true));
  }
}

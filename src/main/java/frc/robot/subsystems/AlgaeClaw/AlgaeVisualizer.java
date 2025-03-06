package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ScheduleCommand;
import frc.robot.Constants;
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
  private static final double shotSpeed = Constants.Claw.SHOOT_SPEED; // Meters per sec
  static Supplier<Pose2d> robotPoseSupplier = () -> new Pose2d();
  static boolean isShooting = false;

  private static final List<Translation2d> algae = new ArrayList<>();
  private static boolean hasAlgae = false;

  static Alert inRangeAlert = new Alert("Not in Shooting Range", AlertType.kWarning);

  private static Pose3d currentPose;

  public static void periodic() {
    if (hasAlgae) {
      inRangeAlert.set(
          AlgaeVisualizer.robotPoseSupplier.get().getX() < 2
              || AlgaeVisualizer.robotPoseSupplier.get().getX() > 7);
    } else {
      inRangeAlert.close();
    }
  }

  public static double calculateLauncherAngle() {
    double robotDistance = robotPoseSupplier.get().getX();
    return Constants.Claw.mapRadians.get(robotDistance);
  }

  public static double calculateAlgaePositionY(
      double timePassed, double launchAngle) { // TODO: change launch
    return Math.sin(robotPoseSupplier.get().getRotation().getRadians())
        * Math.cos(launchAngle)
        * shotSpeed
        * timePassed;
  }

  public static double calculateAlgaePositionX(double timePassed, double launchAngle) {
    return Math.cos(launchAngle)
        * Math.cos(robotPoseSupplier.get().getRotation().getRadians())
        * shotSpeed
        * timePassed;
  }

  public static double calculateAlgaePositionZ(
      double timePassed, double gravity, double launchAngle) {
    return Math.sin(launchAngle) * shotSpeed * timePassed + gravity * 0.5 * timePassed * timePassed;
  }

  public static void setRobotPoseSupplier(Supplier<Pose2d> supplier) {
    robotPoseSupplier = supplier;
  }

  public static boolean hasAlgae() {
    return hasAlgae;
  }

  public static void setHasAlgae(Boolean state) {
    hasAlgae = state;
  }

  /** Show all staged notes for alliance */
  public static void showAlgae() {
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
                        Units.inchesToMeters(8),
                        new Rotation3d()))
            .toArray(Pose3d[]::new)); // 3d Poses for Visualization on 3d Field
  }

  public static void clearAlgae() {
    algae.clear();
    showAlgae();
  }

  public static void resetAlgae() {
    clearAlgae();
    addAlgae();
  }

  static Translation2d temp;

  public static void addAlgae() {
    for (int i = 0; i < 5; i++) {
      while (algae.contains(temp)) {
        temp =
            new Pose3d(Math.random() * 6, Math.random() * 6, 0, new Rotation3d())
                .getTranslation()
                .toTranslation2d();
      }
      algae.add(temp);
    }
    showAlgae();
  }

  public static void takeAlgae(int intakedAlgae) {
    algae.set(intakedAlgae, null);
    showAlgae();
    hasAlgae = true;
  }

  public static Command takeAlgae() {
    return Commands.runOnce(
        () -> {
          for (int i = 0; i < algae.size(); i++) {
            if (algae.get(i) != null
                && algae.get(i).getDistance(robotPoseSupplier.get().getTranslation())
                    < Constants.Claw.INTAKE_TOLERANCE) {
              takeAlgae(i);
              hasAlgae = true;
              break;
            }
          }
        });
  }

  public static void ejectAlgae() {
    hasAlgae = false;
  }

  private static final Transform3d launcherTransform =
      new Transform3d(0.35, 0, 0.8, new Rotation3d(0.0, Units.degreesToRadians(-55.0), 0.0));

  public static Command linearShoot(double elevatorHeight) {
    return new ScheduleCommand( // Branch off and exit immediately
        Commands.defer(
                () -> {
                  isShooting = true;
                  final Pose3d startPose =
                      new Pose3d(robotPoseSupplier.get())
                          .transformBy(launcherTransform)
                          .transformBy(new Transform3d(0, 0, elevatorHeight, new Rotation3d()));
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
                            ejectAlgae();
                            isShooting = false;
                          });
                },
                Set.of())
            .ignoringDisable(true));
  }

  // not ejecting algae or launching properly
  public static Command shoot(double gravity, double elevatorHeight) {
    return new ScheduleCommand( // Branch off and exit immediately
        Commands.defer(
                () -> {
                  isShooting = true;
                  final Pose3d startPose =
                      new Pose3d(robotPoseSupplier.get())
                          .transformBy(launcherTransform)
                          .transformBy(new Transform3d(0, 0, elevatorHeight, new Rotation3d()));
                  final double launchAngle = calculateLauncherAngle();
                  // .transformBy(alignRobot());
                  Logger.recordOutput("Start Pose", startPose);
                  final boolean isRed =
                      DriverStation.getAlliance().isPresent()
                          && DriverStation.getAlliance().get().equals(Alliance.Red);
                  final Pose3d endPose = new Pose3d(isRed ? redBarge : blueBarge, new Rotation3d());
                  Logger.recordOutput("End Pose", endPose);
                  final Timer timer = new Timer();
                  timer.start();
                  return Commands.run(
                          () -> {
                            currentPose =
                                new Pose3d(
                                    calculateAlgaePositionX(timer.get(), launchAngle),
                                    calculateAlgaePositionY(timer.get(), launchAngle),
                                    calculateAlgaePositionZ(timer.get(), gravity, launchAngle),
                                    new Rotation3d());
                            Logger.recordOutput("timer", timer.get());
                            Logger.recordOutput(
                                "AlgaeVisualizer",
                                new Pose3d[] {
                                  currentPose.transformBy(
                                      new Transform3d(startPose.getTranslation(), new Rotation3d()))
                                });
                          })
                      .until(() -> currentPose.equals(endPose))
                      .finallyDo(
                          () -> {
                            Logger.recordOutput("AlgaeVisualizer", new Pose3d[] {});
                            ejectAlgae();
                            timer.stop();
                            isShooting = false;
                          });
                },
                Set.of())
            .ignoringDisable(true));
  }
}

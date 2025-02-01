package frc.robot.subsystems.AlgaeClaw;

import edu.wpi.first.math.MathUtil;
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
  private static final double shotSpeed = 3.0; // Meters per sec
  private static Supplier<Pose2d> robotPoseSupplier = () -> new Pose2d();

  private static final List<Translation2d> algae = new ArrayList<>();
  private static boolean hasAlgae = true;

  // public static Transform3d alignRobot() {
  //   return new Transform3d(
  //       robotPoseSupplier.get().getX(),
  //       robotPoseSupplier.get().getY(),
  //       0.8,
  //       new Rotation3d(0, 0, 2 * Math.PI - robotPoseSupplier.get().getRotation().getRadians()));
  // }

  public static double calculateLauncherAngle() {
    double robotDistance = robotPoseSupplier.get().getX();
    if (robotDistance < 2 || robotDistance > 7) {
      robotDistance = MathUtil.clamp(robotDistance, 2, 7);
    }
    return Constants.Claw.mapRadians.get(robotDistance);
  }

  public static double calculateInitialAlgaeVelocityX() {
    return Math.cos(calculateLauncherAngle()) * shotSpeed;
  }

  public static double calculateInitialAlgaeVelocityZ() {
    return Math.sin(calculateLauncherAngle()) * shotSpeed;
  }

  public static double calculateInitialAlgaeVelocityY() {
    return Math.sin(calculateLauncherAngle()) * shotSpeed;
  }

  public static double calculateAlgaePositionX(double timePassed, double gravity) {
    return robotPoseSupplier.get().getX() + calculateInitialAlgaeVelocityX() * timePassed;
  }

  public static double calculateAlgaePositionY(double timePassed, double gravity) {
    return robotPoseSupplier.get().getY() + calculateInitialAlgaeVelocityY() * timePassed;
  }

  public static double calculateAlgaePositionZ(double timePassed, double gravity) {
    return 0 // TODO: Change to match elevator height
        + calculateInitialAlgaeVelocityZ() * timePassed
        + 0.5 * gravity * timePassed * timePassed;
  }

  public static void setRobotPoseSupplier(Supplier<Pose2d> supplier) {
    robotPoseSupplier = supplier;
  }

  public static boolean hasAlgae() {
    return hasAlgae;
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
                    < Constants.Claw.INTAKE_TOLERANCE) { // TODO: use Equals util for this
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

  public static Command linearShoot() {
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
                            ejectAlgae();
                          });
                },
                Set.of())
            .ignoringDisable(true));
  }

  // not ejecting algae or launching properly
  public static Command shoot(double gravity) {
    return new ScheduleCommand( // Branch off and exit immediately
        Commands.defer(
                () -> {
                  final Pose3d startPose =
                      new Pose3d(robotPoseSupplier.get()).transformBy(launcherTransform);
                  // .transformBy(alignRobot());
                  Logger.recordOutput("Start Pose", startPose);
                  final boolean isRed =
                      DriverStation.getAlliance().isPresent()
                          && DriverStation.getAlliance().get().equals(Alliance.Red);
                  final Pose3d endPose = new Pose3d(isRed ? redBarge : blueBarge, new Rotation3d());
                  // endPose.transformBy(
                  //     new Transform3d(
                  //         0, endPose.getY() - robotPoseSupplier.get().getY(), 0, new
                  // Rotation3d()));
                  Logger.recordOutput("End Pose", endPose);
                  final Timer timer = new Timer();
                  timer.start();
                  return Commands.run(
                          () -> {
                            Logger.recordOutput(
                                "AlgaeVisualizer",
                                new Pose3d[] {
                                  (startPose.transformBy(
                                      new Transform3d(
                                          calculateAlgaePositionX(timer.get(), gravity),
                                          calculateAlgaePositionY(
                                              timer.get(), gravity), // TODO: get real value
                                          calculateAlgaePositionZ(timer.get(), gravity),
                                          new Rotation3d())))
                                });
                          })
                      .until(
                          () ->
                              startPose.equals(endPose)
                                  || endPose.getZ() + calculateAlgaePositionZ(timer.get(), gravity)
                                      < 0)
                      .finallyDo(
                          () -> {
                            Logger.recordOutput("AlgaeVisualizer", new Pose3d[] {});
                            ejectAlgae();
                            timer.stop();
                          });
                },
                Set.of())
            .ignoringDisable(true));
  }
}

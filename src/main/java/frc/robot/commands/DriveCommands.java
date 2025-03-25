// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import frc.robot.RobotState;
import frc.robot.SuperStructure.BranchSelection;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.EqualsUtil;
import frc.robot.util.RepulsorFieldPlanner;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class DriveCommands {
  private static final double DEADBAND = 0.1;
  private static final double ANGLE_KP = 5.0;
  private static final double ANGLE_KD = 0.4;
  private static final double ANGLE_MAX_VELOCITY = 8.0;
  private static final double ANGLE_MAX_ACCELERATION = 20.0;
  private static final double FF_START_DELAY = 2.0; // Secs
  private static final double FF_RAMP_RATE = 0.1; // Volts/Sec
  private static final double WHEEL_RADIUS_MAX_VELOCITY = 1.0 * 6; // Rad/Sec
  private static final double WHEEL_RADIUS_RAMP_RATE = 0.2 * 6; // Rad/Sec^2

  private DriveCommands() {}

  private static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
    // Apply deadband
    double linearMagnitude = MathUtil.applyDeadband(Math.hypot(x, y), DEADBAND);
    Rotation2d linearDirection = new Rotation2d(Math.atan2(y, x));

    // Square magnitude for more precise control
    linearMagnitude = linearMagnitude * linearMagnitude;

    // Return new linear velocity
    return new Pose2d(new Translation2d(), linearDirection)
        .transformBy(new Transform2d(Math.min(linearMagnitude, 1), 0.0, new Rotation2d()))
        .getTranslation();
  }

  // public static Command autoAlignToPose(
  //     Drive drive,
  //     Supplier<Pose2d> targetPoseSupplier,
  //     Supplier<Translation2d> feedforwardSupplier,
  //     boolean slowMode) {
  //   AutoAlignController autoAlignController =
  //       new AutoAlignController(targetPoseSupplier, feedforwardSupplier, slowMode);
  //   return Commands.run(() -> drive.runVelocity(autoAlignController.update()), drive)
  //       .until(() -> autoAlignController.atGoal());
  // }

  /**
   * Field relative drive command using two joysticks (controlling linear and angular velocities).
   */
  public static Command joystickDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier) {
    return Commands.run(
        () -> {
          // Get linear velocity
          Translation2d linearVelocity =
              getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

          // Apply rotation deadband
          double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

          // Square rotation value for more precise control
          omega = Math.copySign(omega * omega, omega);

          // Convert to field relative speeds & send command
          ChassisSpeeds speeds =
              new ChassisSpeeds(
                  linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                  linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                  omega * drive.getMaxAngularSpeedRadPerSec());

          boolean isFlipped =
              DriverStation.getAlliance().isPresent()
                  && DriverStation.getAlliance().get() == Alliance.Red;
          drive.runVelocity(
              ChassisSpeeds.fromFieldRelativeSpeeds(
                  speeds,
                  isFlipped
                      ? drive.getRotation().plus(new Rotation2d(Math.PI))
                      : drive.getRotation()));
        },
        drive);
  }

  public static Command robotRelativeDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier) {
    return Commands.run(
        () -> {
          // Get linear velocity
          Translation2d linearVelocity =
              getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

          // Apply rotation deadband
          double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

          // Square rotation value for more precise control
          omega = Math.copySign(omega * omega, omega);

          // Convert to field relative speeds & send command
          ChassisSpeeds speeds =
              new ChassisSpeeds(
                  linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                  linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                  omega * drive.getMaxAngularSpeedRadPerSec());
          drive.runVelocity(speeds);
        },
        drive);
  }

  // supplier branch true = left, supplier branch false = right
  public static Command goToBranchWithObstaclesRepulsor(
      Drive drive, Supplier<BranchSelection> leftOrRightBranch) {
    RepulsorFieldPlanner obstacles = new RepulsorFieldPlanner();
    return Commands.run(
        () -> {
          Pose2d targetPose = currentBranchPose(leftOrRightBranch);
          obstacles.setGoal(targetPose.getTranslation());
          drive.choreoController(
              obstacles.getCmd(
                  drive.getPose(), drive.getChassisSpeeds(), 2, true, targetPose.getRotation()));
        },
        drive);
  }

  public static Command goToBranch(Drive drive, Supplier<BranchSelection> leftOrRightBranch) {
    return new DriveToPose(drive, () -> currentBranchPose(leftOrRightBranch), () -> false)
        .beforeStarting(new InstantCommand(() -> RobotState.getInstance().setReadyToPrep(true)))
        // After finishing the drive command
        .andThen(
            new InstantCommand(
                () -> {
                  RobotState.getInstance()
                      .setReadyToAutoScore(RobotState.getInstance().isAtBranchPose());
                  RobotState.getInstance().setAtBranchPose(false);
                })); // set the branch selected
  }

  public static Command scoreAtArbitraryPose(
      Drive drive, Supplier<Pose2d> targetPose, double prepTolerance) {
    return new ParallelCommandGroup(
        new DriveToPose(drive, targetPose, () -> true)
            .andThen(
                new InstantCommand(
                    () -> {
                      RobotState.getInstance()
                          .setReadyToAutoScore(RobotState.getInstance().isAtBranchPose());
                      RobotState.getInstance().setAtBranchPose(false);
                    })),
        Commands.waitUntil(
                () ->
                    EqualsUtil.GeomExtensions.epsilonEquals(
                        drive.getPose(), targetPose.get(), prepTolerance, 0.1))
            .andThen(new InstantCommand(() -> RobotState.getInstance().setReadyToPrep(true))));
  }

  public static Pose2d currentBranchPose(Supplier<BranchSelection> branch) {
    return branch.get() == BranchSelection.LEFT
        ? RobotState.getInstance().getLeftBranchPose()
        : RobotState.getInstance().getRightBranchPose();
  }

  //   public static Command goToBranchWithObstacles(
  //       Drive drive, Strafe strafe, BooleanSupplier branch) {
  //     RepulsorFieldPlanner obstacles = new RepulsorFieldPlanner();
  //     return Commands.run(
  //         () -> {
  //           Pose2d targetPose = drive.getLeftorRightBranch(branch.getAsBoolean());
  //           double strafeTargetRobotRelative = targetPose.minus(drive.getPose()).getX();
  //           Logger.recordOutput(
  //               "strafeTarget",
  //               drive
  //                   .getPose()
  //                   .transformBy(
  //                       new Transform2d(strafeTargetRobotRelative, 0, new Rotation2d(Math.PI /
  // 2))));
  //           Logger.recordOutput(
  //               "strafeSetpointBranch",
  //               strafe.strafeMetersToReachRobotRelative(strafeTargetRobotRelative));
  //           obstacles.setGoal(targetPose.getTranslation());
  //
  // strafe.clampedPID(strafe.strafeMetersToReachRobotRelative(strafeTargetRobotRelative));
  //           drive.choreoController(
  //               obstacles.getCmd(
  //                   drive.getPose(), drive.getChassisSpeeds(), 4, true,
  // targetPose.getRotation()));
  //         },
  //         drive,
  //         strafe);
  //   }

  // public static Command alignToFieldPoseWithObstacles(Drive drive, Pose2d targetPose) {
  //   RepulsorFieldPlanner obstacles = new RepulsorFieldPlanner();
  //   return Commands.run(
  //       () -> {
  //         double a =
  //             -((targetPose.getY() - drive.getPose().getY())
  //                 / (targetPose.getX() - drive.getPose().getX()));
  //         double b = 1;
  //         double c =
  //             +((targetPose.getX() * drive.getPose().getY()
  //                     - drive.getPose().getX() * targetPose.getY())
  //                 / (targetPose.getX() - drive.getPose().getX()));
  //         obstacles.setGoal(targetPose.getTranslation());
  //         drive.choreoController(
  //             obstacles.getCmd(
  //                 drive.getPose(), drive.getChassisSpeeds(), 4, true, targetPose.getRotation()));
  //         // if (RepulsorFieldPlanner.checkCollision(a, b, c)) {
  //         //   obstacles.setGoal(targetPose.getTranslation());
  //         //   drive.choreoController(
  //         //       obstacles.getCmd(
  //         //           drive.getPose(), drive.getChassisSpeeds(), 4, true, new Rotation2d()));
  //         // } else {
  //         //   drive.runVelocity(autoAlignController.update());
  //         // }
  //       },
  //       drive);
  // }

  public static Command alignToFieldPose(Drive drive, Pose2d targetPose) {
    // Create PID Controllers for X, Y, and Theta
    ProfiledPIDController xController =
        new ProfiledPIDController(2.0, 0.0, 0.0, new TrapezoidProfile.Constraints(3.0, 2.0));
    ProfiledPIDController yController =
        new ProfiledPIDController(2.0, 0.0, 0.0, new TrapezoidProfile.Constraints(3.0, 2.0));
    ProfiledPIDController thetaController =
        new ProfiledPIDController(
            2.5, 0.0, 0.0, new TrapezoidProfile.Constraints(Math.PI, Math.PI / 2.0));

    thetaController.enableContinuousInput(-Math.PI, Math.PI);

    return Commands.run(
            () -> {
              Pose2d currentPose = drive.getPose();

              // Calculate speeds
              double xSpeed = xController.calculate(currentPose.getX(), targetPose.getX());
              double ySpeed = yController.calculate(currentPose.getY(), targetPose.getY());
              double thetaSpeed =
                  thetaController.calculate(
                      currentPose.getRotation().getRadians(),
                      targetPose.getRotation().getRadians());

              // Command the drivetrain
              drive.runVelocity(
                  ChassisSpeeds.fromFieldRelativeSpeeds(
                      xSpeed, ySpeed, thetaSpeed, currentPose.getRotation()));
            },
            drive)
        .beforeStarting(
            () -> {
              Pose2d currentPose = drive.getPose();
              xController.reset(currentPose.getX());
              yController.reset(currentPose.getY());
              thetaController.reset(currentPose.getRotation().getRadians());
            })
        .finallyDo((interrupted) -> drive.stop());
  }

  /**
   * Field relative drive command using joystick for linear control and PID for angular control.
   * Possible use cases include snapping to an angle, aiming at a vision target, or controlling
   * absolute rotation with a joystick.
   */
  public static Command joystickDriveAtAngle(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> rotationSupplier) {

    // Create PID controller
    ProfiledPIDController angleController =
        new ProfiledPIDController(
            ANGLE_KP,
            0.0,
            ANGLE_KD,
            new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    // Construct command
    return Commands.run(
            () -> {
              // Get linear velocity
              Translation2d linearVelocity =
                  getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

              // Calculate angular speed
              double omega =
                  angleController.calculate(
                      drive.getRotation().getRadians(), rotationSupplier.get().getRadians());

              // Convert to field relative speeds & send command
              ChassisSpeeds speeds =
                  new ChassisSpeeds(
                      linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                      linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                      omega);
              boolean isFlipped =
                  DriverStation.getAlliance().isPresent()
                      && DriverStation.getAlliance().get() == Alliance.Red;
              drive.runVelocity(
                  ChassisSpeeds.fromFieldRelativeSpeeds(
                      speeds,
                      isFlipped
                          ? drive.getRotation().plus(new Rotation2d(Math.PI))
                          : drive.getRotation()));
            },
            drive)

        // Reset PID controller when command starts
        .beforeStarting(() -> angleController.reset(drive.getRotation().getRadians()));
  }

  /**
   * Measures the velocity feedforward constants for the drive motors.
   *
   * <p>This command should only be used in voltage control mode.
   */
  public static Command feedforwardCharacterization(Drive drive) {
    List<Double> velocitySamples = new LinkedList<>();
    List<Double> voltageSamples = new LinkedList<>();
    Timer timer = new Timer();

    return Commands.sequence(
        // Reset data
        Commands.runOnce(
            () -> {
              velocitySamples.clear();
              voltageSamples.clear();
            }),

        // Allow modules to orient
        Commands.run(
                () -> {
                  drive.runCharacterization(0.0);
                },
                drive)
            .withTimeout(FF_START_DELAY),

        // Start timer
        Commands.runOnce(timer::restart),

        // Accelerate and gather data
        Commands.run(
                () -> {
                  double voltage = timer.get() * FF_RAMP_RATE;
                  drive.runCharacterization(voltage);
                  velocitySamples.add(drive.getFFCharacterizationVelocity());
                  voltageSamples.add(voltage);
                },
                drive)

            // When cancelled, calculate and print results
            .finallyDo(
                () -> {
                  int n = velocitySamples.size();
                  double sumX = 0.0;
                  double sumY = 0.0;
                  double sumXY = 0.0;
                  double sumX2 = 0.0;
                  for (int i = 0; i < n; i++) {
                    sumX += velocitySamples.get(i);
                    sumY += voltageSamples.get(i);
                    sumXY += velocitySamples.get(i) * voltageSamples.get(i);
                    sumX2 += velocitySamples.get(i) * velocitySamples.get(i);
                  }
                  double kS = (sumY * sumX2 - sumX * sumXY) / (n * sumX2 - sumX * sumX);
                  double kV = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);

                  NumberFormat formatter = new DecimalFormat("#0.00000");
                  Logger.recordOutput("FF ks:", formatter.format(kS));
                  Logger.recordOutput("FF kv:", formatter.format(kV));
                  System.out.println("********** Drive FF Characterization Results **********");
                  System.out.println("\tkS: " + formatter.format(kS));
                  System.out.println("\tkV: " + formatter.format(kV));
                  Logger.recordOutput("DriveTrain kS", formatter.format(kS));
                  Logger.recordOutput("DriveTrain kV", formatter.format(kV));
                }));
  }

  /** Measures the robot's wheel radius by spinning in a circle. */
  public static Command wheelRadiusCharacterization(Drive drive) {
    SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    return Commands.parallel(
        // Drive control sequence
        Commands.sequence(
            // Reset acceleration limiter
            Commands.runOnce(
                () -> {
                  limiter.reset(0.0);
                }),

            // Turn in place, accelerating up to full speed
            Commands.run(
                () -> {
                  double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                  Logger.recordOutput("wheel characterization speed", speed);
                  drive.runVelocity(new ChassisSpeeds(0.0, 0.0, speed));
                },
                drive)),

        // Measurement sequence
        Commands.sequence(
            // Wait for modules to fully orient before starting measurement
            Commands.waitSeconds(1.0),

            // Record starting measurement
            Commands.runOnce(
                () -> {
                  state.positions = drive.getWheelRadiusCharacterizationPositions();
                  state.lastAngle = drive.getRotation();
                  state.gyroDelta = 0.0;
                }),

            // Update gyro delta
            Commands.run(
                    () -> {
                      var rotation = drive.getRotation();
                      Logger.recordOutput("lastAngle", state.lastAngle);
                      Logger.recordOutput("gyroDelta", state.gyroDelta);
                      state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                      state.lastAngle = rotation;
                    })

                // When cancelled, calculate and print results
                .finallyDo(
                    () -> {
                      double[] positions = drive.getWheelRadiusCharacterizationPositions();
                      double wheelDelta = 0.0;
                      for (int i = 0; i < 4; i++) {
                        wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
                      }
                      double wheelRadius = (state.gyroDelta * Drive.DRIVE_BASE_RADIUS) / wheelDelta;

                      NumberFormat formatter = new DecimalFormat("#0.000");
                      Logger.recordOutput(
                          "Characterization: Wheel Radisu (inch)", formatter.format(wheelRadius));
                      System.out.println(
                          "********** Wheel Radius Characterization Results **********");
                      System.out.println(
                          "\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
                      System.out.println(
                          "\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
                      System.out.println(
                          "\tWheel Radius: "
                              + formatter.format(wheelRadius)
                              + " meters, "
                              + formatter.format(Units.metersToInches(wheelRadius))
                              + " inches");
                    })));
  }

  private static class WheelRadiusCharacterizationState {
    double[] positions = new double[4];
    Rotation2d lastAngle = new Rotation2d();
    double gyroDelta = 0.0;
  }
}

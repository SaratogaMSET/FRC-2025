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

package frc.robot.subsystems.drive;

import java.util.Optional;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.targeting.PhotonTrackedTarget;

import com.ctre.phoenix6.CANBus;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.FieldConstants;
import frc.robot.RobotState;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Vision.Vision;
import frc.robot.subsystems.Vision.VisionIO;
import frc.robot.subsystems.Vision.VisionIO.VisionIOInputs;
import frc.robot.subsystems.Vision.VisionIOReal;
import frc.robot.subsystems.Vision.VisionIOSim;
import frc.robot.util.EqualsUtil;
import frc.robot.util.GeomUtil;
import frc.robot.util.TippingUtil;

public class Drive extends SubsystemBase {
  // TunerConstants doesn't include these constants, so they are declared locally
  static final double ODOMETRY_FREQUENCY =
      new CANBus(TunerConstants.DrivetrainConstants.CANBusName).isNetworkFD() ? 250.0 : 100.0;

  public static final double DRIVE_BASE_RADIUS =
      Math.max(
          Math.max(
              Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
              Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
          Math.max(
              Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
              Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  public static final double DRIVE_WIDTH = TunerConstants.FrontLeft.LocationX * 2;
  public static final double DRIVE_HEIGHT = TunerConstants.FrontLeft.LocationY * 2;

  private static final double ROBOT_MASS_KG = Units.lbsToKilograms(70); // TODO: UPDATE
  private static final double ROBOT_MOI = 1.12; // TODO: UPDATE
  /*
    4 * 6.3 * DRIVE_BASE_RADIUS * DRIVE_BASE_RADIUS
            + (57 - 4 * 6.3)
                * DRIVE_WIDTH
                * DRIVE_HEIGHT; // https://choreo.autos/usage/estimating-moi/
  */
  private static final double WHEEL_COF = 1.5; // TODO: UPDATE
  private static final RobotConfig PP_CONFIG =
      new RobotConfig(
          ROBOT_MASS_KG,
          ROBOT_MOI,
          new ModuleConfig(
              TunerConstants.FrontLeft.WheelRadius,
              TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
              WHEEL_COF,
              DCMotor.getKrakenX60Foc(1)
                  .withReduction(TunerConstants.FrontLeft.DriveMotorGearRatio),
              TunerConstants.FrontLeft.SlipCurrent,
              1),
          getModuleTranslations());

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final Vision[] cameras;
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert("Disconnected gyro, using kinematics as fallback.", AlertType.kError);

  private final SwerveSetpointGenerator setpointGenerator;
  private SwerveSetpoint previousSetpoint;

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());
  private Rotation2d rawGyroRotation = new Rotation2d();
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };

  private SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, new Pose2d());

  private SwerveDriveOdometry odometryBlind =
      new SwerveDriveOdometry(kinematics, rawGyroRotation, lastModulePositions);

  boolean isVisionTargetSeen = false;
  private boolean seeded = false;

  private PIDController autoXController = new PIDController(1, 0, 0);
  private PIDController autoYController = new PIDController(1, 0, 0);
  private PIDController autoThetaController = new PIDController(1.0, 0, 0);

  /* For vision solves. Do we want this in robotState instead? */
  private final TimeInterpolatableBuffer<Rotation2d> headingBuffer =
      TimeInterpolatableBuffer.createBuffer(1.0);

  public void registerHeadingState(Rotation2d robotAngle, double timestamp) {
    headingBuffer.addSample(timestamp, robotAngle);
  }

  public Optional<Rotation2d> getHeadingSample(double timestamp) {
    return headingBuffer.getSample(timestamp);
  }

  public Drive(
      Vision[] visionIOs,
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {

    cameras = new Vision[visionIOs.length];

    for (int i = 0; i < visionIOs.length; i++) {
      cameras[i] = visionIOs[i];
    }
    autoThetaController.enableContinuousInput(-Math.PI, Math.PI);

    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    // Usage reporting for swerve template
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    setpointGenerator =
        new SwerveSetpointGenerator(
            PP_CONFIG, // The robot configuration. This is the same config used for generating
            // trajectories and running path following commands.
            Units.rotationsToRadians(
                10.0) // The max rotation velocity of a swerve module in radians per second. This
            // should probably be stored in your Constants file
            );

    // Initialize the previous setpoint to the robot's current speeds & module states
    ChassisSpeeds currentSpeeds =
        getChassisSpeeds(); // Method to get current robot-relative chassis speeds
    SwerveModuleState[] currentStates =
        getModuleStates(); // Method to get the current swerve module states
    previousSetpoint =
        new SwerveSetpoint(
            currentSpeeds, currentStates, DriveFeedforwards.zeros(PP_CONFIG.numModules));

    Logger.recordOutput("RobotMOI", ROBOT_MOI);
    Logger.recordOutput("Robot_DRIVE_BASE_RADIUS", DRIVE_BASE_RADIUS);

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  public static Vision[] createCamerasReal() {
    int last_index = 1;
    Vision[] cams = new Vision[last_index + 1];
    for (int i = 0; i <= last_index; i++) {
      cams[i] = new Vision(new VisionIOReal(i));
    }
    return cams;
  }

  public static Vision[] createCamerasSim() {
    return new Vision[] { // new Vision(new VisionIOSim(0)),
      new Vision(new VisionIOSim(1))
      // new Vision(new VisionIOSim(2)),
      // new Vision(new VisionIOSim(3)),
      // new Vision(new VisionIOSim(4)),
      // new Vision(new VisionIOSim(5))
    };
  }

  public static Vision[] createVisionIOs() {
    return new Vision[] {new Vision(new VisionIO() {})};
  }

  // Units: meters
  // TODO: Potentially Wrong, double check docs
  public double distanceToAprilTag(int targetIndex, VisionIOInputs inputs, int i) {
    PhotonTrackedTarget target = inputs.pipelineResult.get(i).targets.get(targetIndex);
    Transform3d bestCameraToTarget = target.getBestCameraToTarget();
    double distance =
        Math.sqrt(
            Math.pow(bestCameraToTarget.getX(), 2)
                + Math.pow(bestCameraToTarget.getY(), 2)
                + Math.pow(bestCameraToTarget.getZ(), 2));
    double angle =
        target.getPitch() + Math.abs(Constants.VisionConstants.CHUM_CAMERA.getRotation().getY());
    return Math.cos(angle) * distance;
  }

  @Override
  public void periodic() {
    odometryLock.lock(); // Prevents odometry updates while reading data
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // Log empty setpoint states when disabled
    if (DriverStation.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
    }

    // Update odometry
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distanceMeters
                    - lastModulePositions[moduleIndex].distanceMeters,
                modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      // Update gyro angle
      if (gyroInputs.connected) {
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the kinematics and module deltas
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Apply update
      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
      odometryBlind.update(rawGyroRotation, modulePositions);
      registerHeadingState(getRotation(), sampleTimestamps[i]);
    }

    /* Update odometry objects */
    RobotState.getInstance().setEstimatedPose(getPose());
    RobotState.getInstance().setBlindOdometryPose(odometryBlind.getPoseMeters());

    ChassisSpeeds robotRelativeVelocity = getChassisSpeeds();
    robotRelativeVelocity.omegaRadiansPerSecond =
        gyroInputs.connected
            ? gyroInputs.yawVelocityRadPerSec
            : robotRelativeVelocity.omegaRadiansPerSecond;

    RobotState.getInstance().setRobotVelocity(robotRelativeVelocity.toTwist2d(0.02));

    isVisionTargetSeen = false;

    for (Vision camera : cameras) {
      int i = 0;
      camera.updateInputs(new Pose3d(getBlindPose()));

      Optional<EstimatedRobotPose> visionData = camera.inputs.estPose.get(i);
      double timestamp = camera.inputs.timestamp.get(i);

      if (!visionData.isPresent()) continue;

      Logger.recordOutput(
          "Vision/6328 Demons", getTyTxSingleTargetPose(camera, 1, i).orElse(new Pose2d()));

      Logger.recordOutput(
          "Vision/Transform to Target",
          camera.inputs.pipelineResult.get(i).targets.get(0).getBestCameraToTarget());

      if (camera.inputs.pipelineResult.get(i).getMultiTagResult().isPresent())
        Logger.recordOutput(
            "Vision/Raw Pose of Camera" + String.valueOf(camera.getIndex()),
            camera.inputs.pipelineResult.get(i).getMultiTagResult().get().estimatedPose.best);
      Logger.recordOutput(
          "Vision/Robot Center Pose of Camera" + String.valueOf(camera.getIndex()),
          visionData.get().estimatedPose); // Serialize for 3dField
      // If too far off the ground, or too far off rotated, we consider it as bad data.
      if (!EqualsUtil.epsilonEquals(visionData.get().estimatedPose.getZ(), 0, 0.25)
          || !EqualsUtil.epsilonEquals(
              visionData.get().estimatedPose.getRotation().getX(), 0, Units.degreesToRadians(12))
          || !EqualsUtil.epsilonEquals(
              visionData.get().estimatedPose.getRotation().getY(), 0, Units.degreesToRadians(12))
          // || visionData.get().targetsUsed.size() <= 1 // Only consider multitag. Thanks 8033.
          // No targets in autonomous
          || (DriverStation.isAutonomous())) {
        // Logger.recordOutput(
        //     "Vision/Vision Pitch(Degrees)",
        //     Units.radiansToDegrees(visionData.get().estimatedPose.getRotation().getY()));
        // Logger.recordOutput(
        //     "Vision/Vision Roll(Degrees)",
        //     Units.radiansToDegrees(visionData.get().estimatedPose.getRotation().getX()));
        visionData = Optional.empty();
      }
      Logger.recordOutput("Distance to April Tag", distanceToAprilTag(0, camera.inputs, i));

      // if (camera.inputs.targetCount.get(i) == 1){
      // }///&& camera.inputs.averageAmbiguity.get(i) > 0.4){} // Consider doing 6328 for high
      // ambiguity.
      visionData = Optional.empty();

      if (!visionData.isPresent()) continue;

      Pose2d inst_pose = visionData.get().estimatedPose.toPose2d();

      if (seeded == false) {
        seeded = true;
        poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), inst_pose);
        Logger.recordOutput("Vision/Seed Pose", inst_pose);
        isVisionTargetSeen = true;
      } else if (visionData.isPresent()) {
        Pose2d trig_pose = camera.inputs.estPoseTrig.get(i).get().estimatedPose.toPose2d();
        if (trig_pose.getTranslation().getDistance(inst_pose.getTranslation())
            > Units.inchesToMeters(2)) {
          poseEstimator.addVisionMeasurement(
              inst_pose, timestamp, findVisionMeasurementStdDevs(visionData.get()));
        } else {
          poseEstimator.addVisionMeasurement(
              trig_pose, timestamp, findVisionMeasurementStdDevs(visionData.get()));
        }
      }
      // if (camera.inputs.targetCount.get(i) == 1){
      //   int tagId = camera.inputs.pipelineResult.get(i).targets.get(0).fiducialId;
      //   Pose2d single_target_trig_pose = getTyTxSingleTargetPose(camera, tagId, i).get();
      //   double max_height = 1; //TODO: Change value
      //   double distance = distanceToAprilTag(tagId,camera.inputs,i);
      // use z,distance,and roll to determine which pose is ambiguous
      // treat 3 values as points and figure out which pose has values closest to (0,distance,0)

      // if (Math.abs() >=){

      // }
      // Pose2d blind_pose = odometryBlind.getPoseMeters();
      // inst_pose = blind_pose.nearest(new
      // ArrayList<>(List.of(inst_pose,single_target_trig_pose)));

      poseEstimator.addVisionMeasurement(
          inst_pose, timestamp, findVisionMeasurementStdDevs(visionData.get()));
      Logger.recordOutput("Vision/Vision Poses", inst_pose);
      // && getPose().getTranslation().getDistance(inst_pose.getTranslation())
      //     > Units.inchesToMeters(2)) {
      isVisionTargetSeen = true;
      Logger.recordOutput("Vision/Vision Timestamp", timestamp);
      i++;
    }
    Logger.recordOutput("Vision/Vision Target Seen?", isVisionTargetSeen);
    Logger.recordOutput("Measured Field Relative Speeds", getFieldRelativeSpeeds());
    Logger.recordOutput("Raw Gyro Rotation", rawGyroRotation);
    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.currentMode != Mode.SIM);
  }

  public static Matrix<N3, N1> findVisionMeasurementStdDevs(EstimatedRobotPose estimation) {
    double sumDistance = 0;
    for (var target : estimation.targetsUsed) {
      var t3d = target.getBestCameraToTarget();

      sumDistance +=
          Math.sqrt(Math.pow(t3d.getX(), 2) + Math.pow(t3d.getY(), 2) + Math.pow(t3d.getZ(), 2));
    }

    double avgDistance = sumDistance / estimation.targetsUsed.size(); // R^2?

    // At two meters it starts trusting vision less!
    var deviation =
        Constants.VisionConstants.visDataSTD
            .times(avgDistance * Constants.VisionConstants.distanceFactor)
            .plus(VecBuilder.fill(0, 0, 100));

    // Fudge rotation to not be considered.
    // TAG_COUNT_DEVIATION_PARAMS
    //     .get(
    //         MathUtil.clamp(
    //             estimation.targetsUsed.size() - 1, 0, TAG_COUNT_DEVIATION_PARAMS.size() - 1))
    //     .computeDeviation(avgDistance);

    return deviation;
  }

  /**
   * Runs the drive at the desired velocity. Robot Relative
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisSpeeds speeds) {
    PathConstraints maxAccelConstraint =
        new PathConstraints(
            Double.POSITIVE_INFINITY,
            TippingUtil.maxAccelWithoutTipping(),
            Double.POSITIVE_INFINITY,
            Double.POSITIVE_INFINITY);
    // Calculate module setpoints
    // ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
    previousSetpoint =
        setpointGenerator.generateSetpoint(
            previousSetpoint, // The previous setpoint
            speeds, // The desired target speeds
            maxAccelConstraint,
            0.02 // The loop time of the robot code, in seconds
            );
    // SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveModuleState[] setpointStates = previousSetpoint.moduleStates();
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, TunerConstants.kSpeedAt12Volts);

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveStates/SetpointsMeasured", getModuleStates());

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /** AUTO ONLY */
  public void runFieldRelativeVelocityAuto(ChassisSpeeds speeds) {
    runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(speeds, getPose().getRotation()));
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  public void choreoController(SwerveSample sample) {
    // Get the current pose of the robot
    Pose2d pose = getPose();
    Logger.recordOutput("Choreo/CurrentPose", sample.getPose());
    Logger.recordOutput(
        "Choreo/FlipPaths",
        DriverStation.getAlliance().isPresent()
            && DriverStation.getAlliance().get() == Alliance.Red);

    // Generate the next speeds for the robot
    ChassisSpeeds speeds =
        new ChassisSpeeds(
            sample.vx + autoXController.calculate(pose.getX(), sample.x),
            sample.vy + autoYController.calculate(pose.getY(), sample.y),
            sample.omega
                + autoThetaController.calculate(pose.getRotation().getRadians(), sample.heading));
    // Apply the generated speeds
    runFieldRelativeVelocityAuto(speeds);
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  public ChassisSpeeds getFieldRelativeSpeeds() {
    return ChassisSpeeds.fromRobotRelativeSpeeds(
        kinematics.toChassisSpeeds(getModuleStates()), rawGyroRotation);
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rotations/sec (Phoenix native units). */
  @AutoLogOutput(key = "SysID Characterization Velocity (rotations/sec)")
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  @AutoLogOutput(key = "Odometry/VisionlessRobot")
  public Pose2d getBlindPose() {
    return odometryBlind.getPoseMeters();
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Resets the current odometry pose. */
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
    odometryBlind.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear speed in meters per sec. */
  @AutoLogOutput
  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
  }

  /** Returns an array of module translations. */
  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
      new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
      new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
      new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
      new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
    };
  }

  /**
   * Optimzied Single Tag Pose Estimate given a tag to align to
   *
   * @param vision
   * @param tagID
   * @return
   */
  public Optional<Pose2d> getTyTxSingleTargetPose(Vision vision, int tagID, int index) {
    PhotonTrackedTarget targetSpecimen = null;

    for (PhotonTrackedTarget target : vision.inputs.pipelineResult.get(index).getTargets()) {
      if (target.getFiducialId() == tagID) {
        targetSpecimen = target;
      }
    }

    if (targetSpecimen == null) return Optional.empty();

    Logger.recordOutput(
        "Vision/Initial Rotations",
        new Pose3d(
            Translation3d.kZero,
            new Rotation3d(
                0,
                -Math.toRadians(targetSpecimen.getPitch()),
                -Math.toRadians(targetSpecimen.getYaw()))));

    // Use 3D distance and tag angles to find robot pose
    Translation2d camToTagTranslation =
        new Pose3d(
                Translation3d.kZero,
                new Rotation3d(
                    0,
                    -Math.toRadians(targetSpecimen.getPitch()),
                    -Math.toRadians(targetSpecimen.getYaw())))
            .transformBy(
                new Transform3d(
                    new Translation3d(
                        targetSpecimen
                            .getBestCameraToTarget()
                            .getTranslation()
                            .getDistance(Translation3d.kZero),
                        0,
                        0),
                    Rotation3d.kZero))
            .getTranslation()
            .rotateBy(
                new Rotation3d(
                    0,
                    vision.inputs.cameraTransform.getRotation().getY(),
                    0)) // potentially flip negative
            .toTranslation2d();

    // double distance2d =
    //     targetSpecimen.getBestCameraToTarget().getTranslation().getDistance(Translation3d.kZero)
    //         * Math.cos(
    //             -vision.inputs.cameraTransform.getRotation().getY()
    //                 + Units.degreesToRadians(targetSpecimen.getPitch()));

    Logger.recordOutput("Vision/CAM TO TAG TRANSLATION", camToTagTranslation);

    Logger.recordOutput(
        "Vision/Distance to Target 6328", camToTagTranslation.getDistance(Translation2d.kZero));
    Logger.recordOutput("Vision/Pitch to Target", targetSpecimen.getPitch());
    Logger.recordOutput("Vision/Yaw to Target", targetSpecimen.getYaw());

    if (getHeadingSample(vision.inputs.timestamp.get(index)).isEmpty()) {
      // new Alert("No Poses In Pose Buffer", AlertType.kWarning);
      return Optional.empty();
    }

    Rotation2d headingSample = getHeadingSample(vision.inputs.timestamp.get(index)).get();

    /* potentially wrong */
    Rotation2d camToTagRotation =
        headingSample.plus(
            vision
                .inputs
                .cameraTransform
                .getRotation()
                .toRotation2d()
                .plus(camToTagTranslation.getAngle()));

    /* TODO: Careful with units and sign */
    // Rotation2d camToTagRotation =
    //     headingSample.plus(
    //         vision
    //             .inputs
    //             .cameraTransform
    //             .getRotation()
    //             .toRotation2d()
    //             .plus(Rotation2d.fromDegrees(-targetSpecimen.getYaw())));

    Logger.recordOutput("Vision/CameraToTagRotation", camToTagRotation);

    if (FieldConstants.aprilTags.getTagPose(tagID).isEmpty()) return Optional.empty();
    var tagPose2d = FieldConstants.aprilTags.getTagPose(tagID).get().toPose2d();

    Translation2d fieldToCameraTranslation =
        new Pose2d(tagPose2d.getTranslation(), camToTagRotation.plus(Rotation2d.kPi))
            .transformBy(GeomUtil.toTransform2d(camToTagTranslation.getNorm(), 0.0))
            .getTranslation();

    // Translation2d fieldToCameraTranslation =
    //     new Pose2d(
    //             tagPose2d.getTranslation(), camToTagRotation.plus(Rotation2d.kPi)) //
    // Rotation2d.kPi
    //         .transformBy(GeomUtil.toTransform2d(distance2d, 0.0))
    //         .getTranslation();

    Pose2d robotPose =
        new Pose2d(
                fieldToCameraTranslation,
                headingSample.plus(vision.inputs.cameraTransform.getRotation().toRotation2d()))
            .transformBy(
                new Transform2d(
                    new Pose3d(
                            vision.inputs.cameraTransform.getTranslation(),
                            vision.inputs.cameraTransform.getRotation())
                        .toPose2d(),
                    Pose2d.kZero));

    robotPose = new Pose2d(robotPose.getTranslation(), headingSample);
    return Optional.of(robotPose);
  }

  /**
   * In Meters, Robot Relative Translation 2d. +x is robot forward, +y is left Untested
   *
   * @return Robot relative transform to gamepiece.
   */
  // get the closest game piece to the robot
  public Optional<Translation2d> distanceToGamepiece(int index) {
    // 0 is the game piece camera
    cameras[0].setPipeline(2);
    if (cameras[0].inputs.targetCount.get(index) == 0) {
      return Optional.empty();
    }
    double closest_dist = Integer.MAX_VALUE;
    Optional<Translation2d> translation = Optional.empty();
    double dist;
    Transform3d transform3d;
    for (PhotonTrackedTarget target : cameras[0].inputs.pipelineResult.get(index).getTargets()) {
      // TODO: Figure out which variable and value corresponds to coral
      if (target.objDetectId == 0) {
        transform3d = target.getBestCameraToTarget();
        dist = transform3d.getTranslation().toTranslation2d().getDistance(Translation2d.kZero);
        if (closest_dist > dist) {
          closest_dist = dist;
          translation.of(transform3d.getTranslation().toTranslation2d());
        }
      }
    }
    return translation;
    // double heightDifference =
    //     Constants.VisionConstants.GAMEPIECE_CAMERA.getZ() - FieldConstants.ALGAE_DIAMETER_METERS;
    // double ty = 0; // TODO: get from camera
    // double depressionAngle = Constants.VisionConstants.GAMEPIECE_CAMERA.getRotation().getY() +
    // ty;
    // return new Translation2d(Math.tan(depressionAngle) * heightDifference, 0);
  }
}

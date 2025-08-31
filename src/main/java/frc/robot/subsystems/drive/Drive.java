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

import static edu.wpi.first.units.Units.*;
import static frc.robot.FieldConstants.Reef.*;

import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.CANBus;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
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
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.FieldConstants;
import frc.robot.RobotState;
import frc.robot.generated.TunerConstants;
// import frc.robot.subsystems.Vision.VisionIOSim;
import frc.robot.util.TippingUtil;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import lombok.Getter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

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

  private static final double ROBOT_MASS_KG = Units.lbsToKilograms(135);
  private static final double ROBOT_MOI = 17.42; // 21 inch square of 135 pounds
  private Field2d field = new Field2d();

  private static final double WHEEL_COF = 1.542; // Black nitrile
  private static final RobotConfig PP_CONFIG = //give pathplanner mass, wheel radius, max module speed, motor model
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

  static final Lock odometryLock = new ReentrantLock(); // ensure consistent reads while updating odometry
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert = //alert when gyro disconnects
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

  private PIDController autoXController = new PIDController(1.2, 0, 0); //closed loop correction when following samples/paths
  private PIDController autoYController = new PIDController(1.2, 0, 0);
  private PIDController autoThetaController = new PIDController(1.2, 0, 0);

  // In terms of where the drivetrain needs to be to score in these positions.
  @Getter private static List<Pose2d> branchScoreLocations;
  @Getter private static List<Pose2d> repulsorIntermediateLocations;

  @Getter private static List<Pose2d> reefFaceCenterRobotPoseLocations;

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
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {

    branchScoreLocations = new ArrayList<>(FieldConstants.Reef.branchLocations);
    repulsorIntermediateLocations = new ArrayList<>(FieldConstants.Reef.branchLocations);
    reefFaceCenterRobotPoseLocations = new ArrayList<>(FieldConstants.Reef.faceLocations);

    for (int i = 0, length = branchScoreLocations.size(); i < length; i++) {
      Pose2d pose = branchScoreLocations.get(i);
      branchScoreLocations.set(
          i,
          pose.transformBy(
              new Transform2d(
                  (DRIVE_BASE_RADIUS * 1.25) - Units.inchesToMeters(0.25),
                  0,
                  new Rotation2d(Math.PI / 2)))); //Shift forward by 1.25 times radius -0.25 in and rotate to face 90 for safe and consistent offset

      repulsorIntermediateLocations.set(
          i,
          pose.transformBy(
              new Transform2d(DRIVE_BASE_RADIUS * 2.5, 0, new Rotation2d(Math.PI / 2))));
    }

    for (int i = 0, length = reefFaceCenterRobotPoseLocations.size(); i < length; i++) {
      Pose2d pose = reefFaceCenterRobotPoseLocations.get(i);
      reefFaceCenterRobotPoseLocations.set(
          i,
          pose.transformBy(
              new Transform2d((DRIVE_BASE_RADIUS * 1.25), 0, new Rotation2d(Math.PI / 2))));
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

    // Logger.recordOutput("RobotMOI", ROBOT_MOI);
    // Logger.recordOutput("Robot_DRIVE_BASE_RADIUS", DRIVE_BASE_RADIUS);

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

  @Override
  public void periodic() {
    if (FieldConstants.Reef.branchLocations != null || FieldConstants.Reef.faceLocations != null) {
      Logger.recordOutput("Autos/Branches", branchScoreLocations.toArray(new Pose2d[0]));
      Logger.recordOutput(
          "Autos/Face Locations", reefFaceCenterRobotPoseLocations.toArray(new Pose2d[0]));
      Logger.recordOutput(
          "Autos/Repulsor Intermediate", repulsorIntermediateLocations.toArray(new Pose2d[0]));
      Logger.recordOutput("Autos/currentBranchLeft", getLeftorRightBranch(true));
      Logger.recordOutput("Autos/currentBranchRight", getLeftorRightBranch(false));
    }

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
    RobotState.getInstance().setLeftBranchPose(getLeftorRightBranch(true));
    RobotState.getInstance().setRightBranchPose(getLeftorRightBranch(false));
    RobotState.getInstance().setFacePose(getNearestReefLocation());

    ChassisSpeeds robotRelativeVelocity = getChassisSpeeds();
    robotRelativeVelocity.omegaRadiansPerSecond =
        gyroInputs.connected
            ? gyroInputs.yawVelocityRadPerSec
            : robotRelativeVelocity.omegaRadiansPerSecond;

    RobotState.getInstance().setRobotVelocity(robotRelativeVelocity.toTwist2d(1));
    field.setRobotPose(getPose());
    SmartDashboard.putData("Debug/Field", field);

    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.currentMode != Mode.SIM);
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
    // SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, TunerConstants.kSpeedAt12Volts);

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveStates/SetpointsMeasured", getModuleStates());

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);

    Logger.recordOutput("SwerveStates/Speed Setpoint", setpointStates[0].speedMetersPerSecond);
    Logger.recordOutput("SwerveStates/Speed", getModuleStates()[0].speedMetersPerSecond);
  }

  public void runVelocityNoGenerator(ChassisSpeeds speeds) {
    runVelocityNoGenerator(speeds, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond));
  }

  public void runVelocityNoGenerator(ChassisSpeeds speeds, double maxVelocity) {
    // Calculate module setpoints
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);

    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, maxVelocity);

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
    runVelocityNoGenerator(ChassisSpeeds.fromFieldRelativeSpeeds(speeds, getPose().getRotation()));
  }

  public void runFieldRelativeVelocityAuto(ChassisSpeeds speeds, double maxSpeed) {
    runVelocityNoGenerator(
        ChassisSpeeds.fromFieldRelativeSpeeds(speeds, getPose().getRotation()), maxSpeed);
  }

  public void runFieldRelativeVelocityWithAccel(ChassisSpeeds speeds) {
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

  public void choreoControllerWithSpeed(SwerveSample sample, double maxSpeedPercent) {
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
    runFieldRelativeVelocityAuto(
        speeds, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond) * maxSpeedPercent);
  }

  public void choreoControllerWithAccel(SwerveSample sample) {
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
    runFieldRelativeVelocityWithAccel(speeds);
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

  @AutoLogOutput(key = "SysID Characterization Position (rotations)")
  public double getFFCharacterizationPosition() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationPosition() / 4.0;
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

  public Pose2d getNearestReefLocation() {
    Pose2d currentPose = getPose();
    return reefFaceCenterRobotPoseLocations.stream()
        .min(
            (loc1, loc2) ->
                Double.compare(
                    currentPose.getTranslation().getDistance(loc1.getTranslation()),
                    currentPose.getTranslation().getDistance(loc2.getTranslation())))
        .orElse(new Pose2d());
  }

  public Pose2d getLeftorRightBranch(boolean left) {
    Pose2d nearestReef = getNearestReefLocation();
    if (nearestReef.equals(new Pose2d())) return new Pose2d(); // Never gonna happen lol
    int index = reefFaceCenterRobotPoseLocations.indexOf(nearestReef);
    int branchIndex = index * 2 + (left ? 1 : 0);
    return branchScoreLocations.get(branchIndex);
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

  // /**
  //  * In Meters, Robot Relative Translation 2d. +x is robot forward, +y is left Untested
  //  *
  //  * @return Robot relative transform to gamepiece.
  //  */
  // public static Translation2d distanceToGamepiece() {
  //   double heightDifference =
  //       Constants.VisionConstants.GAMEPIECE_CAMERA.getZ() - FieldConstants.ALGAE_DIAMETER_METERS;
  //   double ty = 0; // TODO: get from camera
  //   double depressionAngle = Constants.VisionConstants.GAMEPIECE_CAMERA.getRotation().getY() +
  // ty;
  //   return new Translation2d(Math.tan(depressionAngle) * heightDifference, 0);
  // }
}

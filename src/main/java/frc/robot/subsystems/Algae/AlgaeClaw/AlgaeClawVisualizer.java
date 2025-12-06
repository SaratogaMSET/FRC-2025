<<<<<<< Updated upstream
<<<<<<< Updated upstream
package frc.robot.subsystems.Algae.AlgaeClaw;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.Supplier;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;
=======
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.Supplier;
import java.util.stream.Stream;

import org.littletonrobotics.junction.Logger;

>>>>>>> Stashed changes
=======
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.Supplier;
import java.util.stream.Stream;

import org.littletonrobotics.junction.Logger;

>>>>>>> Stashed changes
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

public class AlgaeClawVisualizer {
    private static final Translation3d blueBarge = FieldConstants.Barge.blueBarge;
    private static final Translation3d redBarge = FieldConstants.Barge.redBarge;
    private static final double shotSpeed = Constants.AlgaeConstants.AlgaeClaw.SHOOT_SPEED;
    
    //Drivetrain Pose
    static Supplier<Pose2d> robotPoseSupplier = () -> new Pose2d();

    static boolean isShooting = false;

    //Randomized Field Algae
    private static final List<Translation2d> algae = new ArrayList<>();


    private static boolean hasAlgae = false;

    static Alert inRangeAlert = new Alert("Not in Shooting Range", AlertType.kWarning);

    //Pose 3D of Algae Currently Being Shot
    private static Pose3d currentPose;

    public static void periodic() {
        //Updates inRangeAlert
        if (hasAlgae) {
            inRangeAlert.set(
                AlgaeClawVisualizer.robotPoseSupplier.get().getX() < 2//TODO: Adjust Constants
                    || AlgaeClawVisualizer.robotPoseSupplier.get().getX() > 7);
        }
        else {
            inRangeAlert.close();
        }
    }

    //Calculates Launcher Angle According to Pre-set Values
    public static double calculateLauncherAngle() {
        double robotDistance = robotPoseSupplier.get().getX();
        return Constants.AlgaeConstants.AlgaeClaw.mapRadians.get(robotDistance);
    }
    
    //Calculates Algae Position (in the y direction) as it is being shot
    //TODO: Check Calculations
    public static double calculateAlgaePositionY(double timePassed, double launchAngle) { // TODO: change launch
        return Math.sin(robotPoseSupplier.get().getRotation().getRadians())
            * Math.cos(launchAngle)
            * shotSpeed
            * timePassed;
    }
      
    //Calculates Algae Position (in the x direction) as it is being shot
    //TODO: Check Calculations
    public static double calculateAlgaePositionX(double timePassed, double launchAngle) {
        return Math.cos(launchAngle)
            * Math.cos(robotPoseSupplier.get().getRotation().getRadians())
            * shotSpeed
            * timePassed;
    }
    
    //Calculates Algae Position (in the z direction) as it is being shot
    //TODO: Check Calculations
    public static double calculateAlgaePositionZ(double timePassed, double gravity, double launchAngle) {
        return Math.sin(launchAngle) * shotSpeed * timePassed + gravity * 0.5 * timePassed * timePassed;
    }
    
    //Set Drivtrain Pose
    public static void setRobotPoseSupplier(Supplier<Pose2d> supplier) {
        robotPoseSupplier = supplier;
    }
        
    public static boolean hasAlgae() {
        return hasAlgae;
    }
        
    public static void setHasAlgae(Boolean state) {
        hasAlgae = state;
    }
        
    /** Show all staged algaes for alliance */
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
        
    
    //Clears Full Algae
    public static void clearAlgae() {
        algae.clear();
        showAlgae();
    }
    
    //Resets field algae
    public static void resetAlgae() {
        clearAlgae();
        addAlgae();
    }
      

    static Translation2d temp;
    
    //Adds more algae to the field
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
    
    //Sents intaked algae pose to null
    public static void takeAlgae(int intakedAlgae) {
        algae.set(intakedAlgae, null);
        showAlgae();
        hasAlgae = true;
    }
    
    //Sets has algae to true if algae is within intakeable distance
    public static Command takeAlgae() {
        return Commands.runOnce(
                () -> {
                  for (int i = 0; i < algae.size(); i++) {
                    if (algae.get(i) != null
                        && algae.get(i).getDistance(robotPoseSupplier.get().getTranslation())
                            < Constants.AlgaeConstants.AlgaeClaw.INTAKE_TOLERANCE) {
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
        
    //Intaked Algae Position
    private static final Transform3d launcherTransform =
        new Transform3d(0.35, 0, 0.8, new Rotation3d(0.0, Units.degreesToRadians(-55.0), 0.0));
        
    public static Command linearShoot(double elevatorHeight) {
        return new ScheduleCommand( // Branch off and exit immediately
            Commands.defer(
                () -> {
                    isShooting = true;
                    //Simulates algae in intake (start pose)
                    final Pose3d startPose =
                        new Pose3d(robotPoseSupplier.get())
                            .transformBy(launcherTransform)
                            .transformBy(new Transform3d(0, 0, elevatorHeight, new Rotation3d()));
                    final boolean isRed =
                        DriverStation.getAlliance().isPresent()
                            && DriverStation.getAlliance().get().equals(Alliance.Red);
                    //Sets target (Barge)
                    final Pose3d endPose =
                        new Pose3d(isRed ? redBarge : blueBarge, startPose.getRotation());
        
                    final double duration =
                            startPose.getTranslation().getDistance(endPose.getTranslation()) / shotSpeed;
                    final Timer timer = new Timer();
                    timer.start();
                    //Simulates Algae being shot
                    return Commands.run(
                        () -> {
                            Logger.recordOutput(
                            "AlgaeVisualizer",
                                new Pose3d[] {
                                    startPose.interpolate(endPose, timer.get() / duration)
                                }
                            );
                        }
                    ).until(() -> timer.hasElapsed(duration))
                        .finallyDo(
                            () -> {
                                Logger.recordOutput("AlgaeVisualizer", new Pose3d[] {});
                                ejectAlgae();
                                isShooting = false;
                            }
                        );
                },
                Set.of()
            ).ignoringDisable(true)
        );
    }
        
    // TODO: FIX
    //Simulates Real-Life Conditions
    public static Command shoot(double gravity, double elevatorHeight) {
        return new ScheduleCommand( // Branch off and exit immediately
            Commands.defer(
                () -> {
                    isShooting = true;
                    //Simulates algae in intake (start pose)
                    final Pose3d startPose =
                        new Pose3d(robotPoseSupplier.get())
                            .transformBy(launcherTransform)
                            .transformBy(new Transform3d(0, 0, elevatorHeight, new Rotation3d()));
                    final double launchAngle = calculateLauncherAngle();
                    Logger.recordOutput("Start Pose", startPose);
                    final boolean isRed =
                        DriverStation.getAlliance().isPresent()
                            && DriverStation.getAlliance().get().equals(Alliance.Red);
                    //Sets target (Barge)
                    final Pose3d endPose = new Pose3d(isRed ? redBarge : blueBarge, new Rotation3d());
                    Logger.recordOutput("End Pose", endPose);
                    final Timer timer = new Timer();
                    timer.start();
                    //Simulates Algae being shot
                    return Commands.run(
                        () -> {
                            //Updates delta position (Current Pose) of Algae according to gravity calculations
                            currentPose =
                                new Pose3d(
                                    calculateAlgaePositionX(timer.get(), launchAngle),
                                    calculateAlgaePositionY(timer.get(), launchAngle),
                                    calculateAlgaePositionZ(timer.get(), gravity, launchAngle),
                                    new Rotation3d());
                            Logger.recordOutput("timer", timer.get());
                            //Simulates Algae Current Pose (offseted by inital pose)
                            Logger.recordOutput(
                                "AlgaeVisualizer",
                                    new Pose3d[] {
                                        currentPose.transformBy(
                                            new Transform3d(startPose.getTranslation(), new Rotation3d())
                                        )
                                    }
                            );
                        }
                    ).until(() -> currentPose.equals(endPose))
                        .finallyDo(
                            () -> {
                                Logger.recordOutput("AlgaeVisualizer", new Pose3d[] {});
                                ejectAlgae();
                                timer.stop();
                                isShooting = false;
                            }
                        );
                },
                Set.of()
            ).ignoringDisable(true)
        );
    }
}



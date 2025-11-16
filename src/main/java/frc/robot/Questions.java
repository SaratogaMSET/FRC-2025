package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.Constants.GroundIntakeConstants;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.Roller.Roller;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

public class Questions {
  // Q1
  // Return a double supplier that always return 5
  public static DoubleSupplier returnFive() {
    return () -> 5;
  }

  // Q2
  // Return a integer supplier that returns the integer parameter
  public static IntSupplier supplyParam(int x) {
    return () -> x;
  }

  // Q3
  // Return a double supplier that returns the sum of two other double suppliers
  public static DoubleSupplier sum(DoubleSupplier supply1, DoubleSupplier supply2) {
    return () -> (supply1.getAsDouble() + supply2.getAsDouble());
  }

  // Q4
  // Return a double supplier that returns the magnitude of a Translation2d supplier
  public static DoubleSupplier magnitude(Supplier<Translation2d> pose) {
    return () -> pose.get().getDistance(new Translation2d(0, 0));
  }

  // Q5
  // Return a Runnable that prints the result of a DoubleSupplier
  public static Runnable printDouble(DoubleSupplier supplier) {
    return () -> System.out.println(supplier.getAsDouble());
  }

  // Q6
  // Return a consumer that takes in a voltage and runs the feeder motor at that voltage
  // See if you can use :: method reference for this problem
  public static Consumer<Double> runFeeder(Roller intake) {
    return intake::setFeederVoltage;
  }
  // Q7
  // Return a runnable that runs intake motor at 8V
  public static Runnable runIntakeAt8V(Roller intake) {
    return () -> intake.setIntakeVoltage(8);
  }
  // Q8
  // Return a command that runs intake and feeder motors at 8V constantly
  // Try using intake.run(...) method
  public static Command runIntakeFeederAt8VConstantly(Roller intake) {
    return intake.run(
        () -> {
          intake.setIntakeVoltage(8);
          intake.setFeederVoltage(8);
        });
  }
  // Q9
  // Return a command that runs intake and feeder motors at a voltage given by a DoubleSupplier
  // REMEMBER THAT FOR COMMANDS YOU CANNOT USE DOUBLE PARAMETERS AND EXPECT THE COMMAND TO
  // AUTOMATICALLY CHANGE
  public static Command runIntakeAndFeeder(Roller intake, DoubleSupplier supplier) {
    return intake.run(
        () -> {
          intake.setIntakeVoltage(supplier.getAsDouble());
          intake.setFeederVoltage(supplier.getAsDouble());
        });
  }
  // Q10
  // Return a command that runs ground intake pivot to a specified angle in radians contionously
  // You probably want to check the GroundIntake class for this one...
  public static Command moveGroundIntakeToAngle(
      GroundIntake groundIntake, DoubleSupplier supplier) {
    return groundIntake.run(
        () -> {
          groundIntake.clampedPID(supplier.getAsDouble());
        });
  }
  // Q11
  // Return a command that runs ground intake pivot to a specified angle in radians until it reaches
  // the angle
  // You probably want to check the GroundIntake class for this one...
  // .until() seems useful...
  public static Command setGroundIntakeUntilPosition(
      GroundIntake groundIntake, DoubleSupplier supplier) {
    return moveGroundIntakeToAngle(groundIntake, supplier)
        .until(() -> groundIntake.atPosition(supplier.getAsDouble()));
  }
  // Q12
  // Return a command that runs ground intake pivot to its maximmum angle,
  // then runs the ground intake pivot to the minimum angle
  // .andthen() seems useful...
  public static Command wiggleGroundIntake(GroundIntake groundIntake) {
    return setGroundIntakeUntilPosition(groundIntake, () -> GroundIntakeConstants.MAX_ANGLE)
        .andThen(setGroundIntakeUntilPosition(groundIntake, () -> GroundIntakeConstants.MIN_ANGLE));
  }
  // Q13
  // Return a command that runs ground intake pivot to its minimmum angle, waits x seconds, then
  // runs to max angle
  public static Command wiggleGroundIntakeWithWait(
      GroundIntake groundIntake, DoubleSupplier supplier) {
    return setGroundIntakeUntilPosition(groundIntake, () -> GroundIntakeConstants.MIN_ANGLE)
        .andThen(
            new WaitCommand(supplier.getAsDouble())
                .andThen(
                    setGroundIntakeUntilPosition(
                        groundIntake, () -> GroundIntakeConstants.MAX_ANGLE)));
  }

  // Q14
  // Use SmartDashboard.putData(...) to log the commands created in Q9-13.
  // Use good names!!! And also put them in the same folder
  // Ex. runIntakeAndFeeder name --> "QuestionCommands/Run Intake and Feeder"
  public static void logAllCommands(Roller roller, GroundIntake groundIntake) {
    SmartDashboard.putData("Questions/Q9", runIntakeAndFeeder(roller, () -> 6.7));
    SmartDashboard.putData("Questions/Q10", moveGroundIntakeToAngle(groundIntake, () -> 6.7));
    SmartDashboard.putData("Questions/Q11", setGroundIntakeUntilPosition(groundIntake, () -> 6.7));
    SmartDashboard.putData("Questions/Q12", wiggleGroundIntake(groundIntake));
    SmartDashboard.putData("Questions/Q13", wiggleGroundIntakeWithWait(groundIntake, () -> 6.7));
  }
}

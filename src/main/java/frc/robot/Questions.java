package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WaitCommand;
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
  public static DoubleSupplier sum(DoubleSupplier a, DoubleSupplier b) {
    return () -> a.getAsDouble() + b.getAsDouble();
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

  // Q6******************************************************************************************
  // Return a consumer that takes in a voltage and runs the feeder motor at that voltage
  // See if you can use :: method reference for this problem
  public static Consumer<Double> runFeeder(Roller intake) {

    return intake::setFeederVoltage;
  }
  /*************************************************************************************************/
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
          intake.setIntakeVoltage(8.0);
          intake.setFeederVoltage(8.0);
        });
  }
  // Q9
  // Return a command that runs intake and feeder motors at a voltage given by a DoubleSupplier
  // REMEMBER THAT FOR COMMANDS YOU CANNOT USE DOUBLE PARAMETERS AND EXPECT THE COMMAND TO
  // AUTOMATICALLY CHANGE
  public static Command runIntakeAndFeeder(Roller roller, DoubleSupplier voltage) {
    return roller.run(
        () -> {
          roller.setFeederVoltage(voltage.getAsDouble());
          roller.setIntakeVoltage(voltage.getAsDouble());
        });
  }
  // Q10
  // Return a command that runs ground intake pivot to a specified angle in radians contionously
  // You probably want to check the GroundIntake class for this one...
  public static Command moveGroundIntakeToAngle(GroundIntake groundIntake, double angle) {
    return groundIntake.run(() -> groundIntake.clampedPID(angle));
  }

  // Q11
  // Return a command that runs ground intake pivot to a specified angle in radians until it reaches
  // the angle
  // You probably want to check the GroundIntake class for this one...
  // .until() seems useful...
  public static Command setGroundIntakeUntilPosition(GroundIntake groundIntake, double angleRads) {
    return moveGroundIntakeToAngle(groundIntake, angleRads)
        .until(() -> groundIntake.atPosition(angleRads));
  }
  // Q12
  // Return a command that runs ground intake pivot to its maximum angle,
  // then runs the ground intake pivot to the minimum angle
  // .andthen() seems useful...
  /** public static final double MIN_ANGLE = 0; public static final double MAX_ANGLE = 2.25; */
  public static Command wiggleGroundIntake(GroundIntake groundIntake) {
    return setGroundIntakeUntilPosition(groundIntake, Constants.GroundIntakeConstants.MIN_ANGLE)
        .andThen(
            setGroundIntakeUntilPosition(groundIntake, Constants.GroundIntakeConstants.MAX_ANGLE));
  }
  // Q13
  // Return a command that runs ground intake pivot to its minimmum angle, waits x seconds, then
  // runs to max angle
  public static Command wiggleGroundIntakeWithWait(GroundIntake groundIntake, Supplier<Double> x) {
    return setGroundIntakeUntilPosition(groundIntake, Constants.GroundIntakeConstants.MIN_ANGLE)
        .andThen(new WaitCommand(x.get()))
        .andThen(
            setGroundIntakeUntilPosition(groundIntake, Constants.GroundIntakeConstants.MAX_ANGLE));
  }

  // Q14
  // Use SmartDashboard.putData(...) to log the commands created in Q9-13.
  // Use good names!!! And also put them in the same folder
  // Ex. runIntakeAndFeeder name --> "QuestionCommands/Run Intake and Feeder"
  public static void log(String name, Command Cmd) {
    SmartDashboard.putData("0.7Commands/" + name, Cmd);
  }

  public static void logAllCommands1(Roller roller, GroundIntake groundIntake) {
    SmartDashboard.putData("0.7Commands/Q9", runIntakeAndFeeder(roller, () -> 10.0));
    SmartDashboard.putData("0.7Commands/Q10", moveGroundIntakeToAngle(groundIntake, 10.0));
    SmartDashboard.putData("0.7Commands/Q11", setGroundIntakeUntilPosition(groundIntake, 10.0));
    SmartDashboard.putData("0.7Commands/Q12", wiggleGroundIntake(groundIntake));
    SmartDashboard.putData("0.7Commands/Q13", wiggleGroundIntakeWithWait(groundIntake, () -> 10.0));
  }

  public static void logAllCommands2(Roller roller, GroundIntake groundIntake) {
    log("Q9", runIntakeAndFeeder(roller, () -> 10.0));
    log("Q10", moveGroundIntakeToAngle(groundIntake, 10.0));
    log("Q11", setGroundIntakeUntilPosition(groundIntake, 10.0));
    log("Q12", wiggleGroundIntake(groundIntake));
    log("Q13", wiggleGroundIntakeWithWait(groundIntake, () -> 10.0));
  }
}

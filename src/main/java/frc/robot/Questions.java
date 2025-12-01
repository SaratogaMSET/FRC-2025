package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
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
    DoubleSupplier fixed = () -> 5.0;
    return fixed;
  }

  // Q2
  // Return a integer supplier that returns the integer parameter
  public static IntSupplier supplyParam(int x) {
    return () -> x;
  }

  // Q3*
  // Return a double supplier that returns the sum of two other double suppliers
  public static DoubleSupplier sum(double start, double amount) {
    double[] c = {start};
    return () -> {
      c[0] = start + amount;
      return c[0];
    };
  }

  // * Q4
  // Return a double supplier that returns the magnitude of a Translation2d supplier

  public static DoubleSupplier magnitude(Supplier<Translation2d> pose) {
    return () -> pose.get().getDistance(new Translation2d(0, 0));
  }

  /* i actually might be geeking
   *  skibidi skibidi skibidi
   *  nevermind i actually fixed it
   *  thank you my little google + 6-7 example questions
   */

  // Q5*
  // Return a Runnable that prints the result of a DoubleSupplier
  public static Runnable printDouble(DoubleSupplier supplier) {
    return () -> System.out.println(supplier.getAsDouble());
  }

  // Q6
  // Return a consumer that takes in a voltage and runs the feeder motor at that voltage
  // See if you can use :: method reference for this problem
  public static Consumer<Double> runFeeder(Roller intake) {
    return intake::setIntakeFeederVoltage;
  }
  // Q7
  // Return a consumer that runs intake motor at 8V
  public static Runnable runIntakeAt8V(Roller intake) {
    return () -> intake.setVoltage(8);
  }
  // Q8
  // Return a command that runs intake and feeder motors at 8V constantly
  // Try using intake.run(...) method
  public static Command runIntakeFeederAt8VConstantly(Roller intake) {
    return new RunCommand(
        () -> {
          intake.setIntakeVoltage(8);
          intake.setIntakeFeederVoltage(8);
        });
  }
  // Q9
  // Return a command that runs intake and feeder motors at a voltage given by a DoubleSupplier
  // REMEMBER THAT FOR COMMANDS YOU CANNOT USE DOUBLE PARAMETERS AND EXPECT THE COMMAND TO
  // AUTOMATICALLY CHANGE
  public static Command runIntakeAndFeeder(Roller intake, Roller feeder, DoubleSupplier voltage) {
    return new RunCommand(
        () -> {
          intake.run(() -> voltage.getAsDouble());
          feeder.run(() -> voltage.getAsDouble());
        },
        intake,
        feeder);
  }

  // Q10
  // Return a command that runs ground intake pivot to a specified angle in radians continuously
  // You probably want to check the GroundIntake class for this one...
  public static Command moveGroundIntakeToAngle(GroundIntake groundIntake, double angleRads) {
    return new RunCommand(() -> groundIntake.clampedPID(angleRads), groundIntake);
  }
  // Q11
  // Return a command that runs ground intake pivot to a specified angle in radians until it reaches
  // the angle
  // You probably want to check the GroundIntake class for this one...
  // .until() seems useful...
  public static Command setGroundIntakeUntilPosition(GroundIntake groundIntake, double angleRads) {
    return new RunCommand(() -> groundIntake.run(null), groundIntake)
        .until(() -> groundIntake.atPosition(angleRads));
  }
  // Q12
  // Return a command that runs ground intake pivot to its maximmum angle,
  // then run the ground intake pivot to the minimum angle
  // .andthen() seems useful...
  public static Command wiggleGroundIntake(GroundIntake groundIntake) {
    return setGroundIntakeUntilPosition(groundIntake, GroundIntakeConstants.MAX_ANGLE)
        .andThen(setGroundIntakeUntilPosition(groundIntake, GroundIntakeConstants.MIN_ANGLE));
  }
  // Q13
  // Return a command that runs ground intake pivot to its minimmum angle, waits x seconds, then
  // runs to max angle
  public static Command wiggleGroundIntakeWithWait(GroundIntake groundIntake, double x) {
    return setGroundIntakeUntilPosition(groundIntake, GroundIntakeConstants.MIN_ANGLE);
  }
  // Q14
  // Use SmartDashboard.putData(...) to log the commands created in Q9-13.
  // Use good names!!! And also put them in the same folder
  // Ex. runIntakeAndFeeder name --> "QuestionCommands/Run Intake and Feeder"
  public static void logAllCommands(
      Roller roller, GroundIntake intake, int voltage, GroundIntake groundIntake) {
    SmartDashboard.putData(
        "QuestionCommands/Run Intake and Feeder", runIntakeAndFeeder(roller, roller, null));
    SmartDashboard.putData(
        "QuestionCommands/Move Ground Intake To Angle", moveGroundIntakeToAngle(intake, 0));
    SmartDashboard.putData(
        "QuestionCommands/Set Ground Intake Until Position",
        setGroundIntakeUntilPosition(intake, 0));
    SmartDashboard.putData(
        "QuestionCommands/Wiggle Ground Intake", wiggleGroundIntake(groundIntake));
    SmartDashboard.putData(
        "QuestionCommands/Wiggle Ground Intake With Wait", wiggleGroundIntakeWithWait(intake, 0));
  }
}

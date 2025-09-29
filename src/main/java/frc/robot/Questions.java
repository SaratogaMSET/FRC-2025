package frc.robot;

import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.Roller.Roller;

public class Questions {
    //supplier: takes no parameters, returns something
    //runnable: runs command, takes no parameters
    //command takes in runnable as parameter

    // Q1
    // Return a double supplier that always return 5
    public static DoubleSupplier returnFive() {
        return () -> 5.0;
    }

    // Q2
    // Return a integer supplier that returns the integer parameter
    public static IntSupplier supplyParam(int x) {
        return () -> x;
    }

    // Q3
    // Return a double supplier that returns the sum of two other double suppliers
    public static DoubleSupplier sum(double x, double y) {
        return () -> x + y;
    }

    // Q4
    // Return a double supplier that returns the magnitude of a Translation2d supplier
    public static DoubleSupplier magnitude(Supplier<Translation2d> pose) {
        return () -> pose.get().getNorm();                                    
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
        return intake::setVoltage; //passes double and sets voltage
    }
    // Q7
    // Return a consumer that runs intake motor at 8V
    public static Runnable runIntakeAt8V(Roller intake) {
        return () -> intake.setVoltage(8.0);
    } 
    // Q8
    // Return a command that runs intake and feeder motors at 8V constantly
    // Try using intake.run(...) method
    public static Command runIntakeFeederAt8VConstantly(Roller intake) {
        return intake.run(runIntakeAt8V(intake));
    }

    // Q9
    // Return a command that runs intake and feeder motors at a voltage given by a DoubleSupplier
    // REMEMBER THAT FOR COMMANDS YOU CANNOT USE DOUBLE PARAMETERS AND EXPECT THE COMMAND TO AUTOMATICALLY CHANGE
    public static Runnable runIntakeAtVoltage(Roller intake, DoubleSupplier voltageSupplier){
        return () -> intake.setVoltage(voltageSupplier.getAsDouble());
    }
    
    public static DoubleSupplier voltageSupplier(double x) {
        return () -> x;
    }

    public static Command runIntakeAndFeeder(Roller intake, DoubleSupplier voltageSupplier) {
        // return Commands.runEnd(
        //     () -> intake.setVoltage(returnFive().getAsDouble()),//run on execute
        //     () -> intake.setVoltage(0),//run on end
        //     intake
        // );
        return intake.run(runIntakeAtVoltage(intake, voltageSupplier));
    }
    // Q10
    // Return a command that runs ground intake pivot to a specified angle in radians contionously
    // You probably want to check the GroundIntake class for this one...
    public static Runnable runIntakeToAngle(GroundIntake groundIntake, DoubleSupplier angleSupplier){
        return () -> groundIntake.setGroundIntakeState(angleSupplier.getAsDouble());
    }
    
    public static DoubleSupplier angleSupplier(double x) {
        return () -> x;
    }

    public static Command moveGroundIntakeToAngle(GroundIntake groundIntake, DoubleSupplier angleSupplier) {
        return groundIntake.run(runIntakeToAngle(groundIntake, angleSupplier));
    }
    // Q11
    // Return a command that runs ground intake pivot to a specified angle in radians until it reaches the angle
    // You probably want to check the GroundIntake class for this one...
    // .until() seems useful...
    public static Command setGroundIntakeUntilPosition(GroundIntake groundIntake /* ...and what else? */) {
        return null;
    }
    // Q12
    // Return a command that runs ground intake pivot to its maximmum angle, 
    // then runs the ground intake pivot to the minimum angle
    // .andthen() seems useful...
    public static Command wiggleGroundIntake(/*What goes here? */) {
        return null;
    }
    // Q13
    // Return a command that runs ground intake pivot to its minimmum angle, waits x seconds, then runs to max angle
    public static Command wiggleGroundIntakeWithWait(/*What goes here? Remember to use double supplier... */) {
        return null;
    }
}

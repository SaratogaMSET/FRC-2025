package frc.robot;

import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake.GroundIntake.GroundIntake;
import frc.robot.subsystems.Intake.Roller.Roller;

public class Questions {
    // Q1
    // Return a double supplier that always return 5
    public static DoubleSupplier returnFive() {
        return ()-> 5;
    }

    // Q2
    // Return a integer supplier that returns the integer parameter
    public static IntSupplier supplyParam(int x) {
        return ()-> x;
    }

    // Q3
    // Return a double supplier that returns the sum of two other double suppliers
    public static DoubleSupplier sum(DoubleSupplier a, DoubleSupplier b ) {
        return () -> a.getAsDouble() + b.getAsDouble();
    }

    // Q4
    // Return a double supplier that returns the magnitude of a Translation2d supplier
    public static DoubleSupplier magnitude(Supplier<Translation2d> pose) {
        return () -> magnitude(pose).getAsDouble(); 
    }

    // Q5
    // Return a Runnable that prints the result of a DoubleSupplier
    Runnable printDouble = () -> System.out.println("result");

printDouble.run();

    // Q6
    // Return a consumer that takes in a voltage and runs the feeder motor at that voltage
    // See if you can use :: method reference for this problem
    public static Consumer<Double> runFeeder(Roller intake) {
        return null;
    }
    // Q7
    // Return a consumer that runs intake motor at 8V
    public static Runnable runIntakeAt8V(Roller intake) {
        return null;
    } 
    // Q8
    // Return a command that runs intake and feeder motors at 8V constantly
    // Try using intake.run(...) method
    public static Command runIntakeFeederAt8VConstantly(Roller intake) {
        return null;
    }
    // Q9
    // Return a command that runs intake and feeder motors at a voltage given by a DoubleSupplier
    // REMEMBER THAT FOR COMMANDS YOU CANNOT USE DOUBLE PARAMETERS AND EXPECT THE COMMAND TO AUTOMATICALLY CHANGE
    public static Command runIntakeAndFeeder(Roller intake) {
        return null;
    }
    // Q10
    // Return a command that runs ground intake pivot to a specified angle in radians contionously
    // You probably want to check the GroundIntake class for this one...
    public static Command moveGroundIntakeToAngle(GroundIntake groundIntake /* ...and what else? */) {
        return null;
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

package frc.robot.subsystems.Intake.Roller;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

/*
 * Whenever you make a subsystem, you MUST extend SubsystemBase (check out inheritance if you wanna know more)
 */
public class Roller extends SubsystemBase {

  /*
   * Interfaces will be covered later; for now just know that IOs and
   * IOInputsAutoLogged needs to be a
   * field in the subsystem, as they handle all of the subsystem logging +
   * actually running subsystem
   */
  private final RollerIO io;
  private final RollerIOInputsAutoLogged inputs = new RollerIOInputsAutoLogged();

  /**
   * Constants go here. Usually when you add a constant, you should specify it's unit (99% of the
   * time SI unit) Constants should be "public static final" so they can be acessed through the
   * class name directly, and can never be changed Finally, naming conditions for constants are
   * ALL_CAPS_WITH_UNDERSCORES
   *
   * <p>#TODO add the following constants:
   */
  public static final double INTAKE_FEEDER_VOLTAGE = 5.75;

  public static final double INTAKE_VOLTAGE = 7;
  public static final double FEEDER_VOLTAGE = 5.75;
  public static final double MICKEY_MOUSE_VOLTAGE = 3.5;
  public static final double MICKY_MOUSE_HOLD_CURRENT = 10;
  public static final double HAND_OFF_CLAW = -5.5;
  public static final double INTAKE_CLAW_GRAB = -2;

  public static final double FEEDER_ROLLER_DIAMETER_METERS = Units.inchesToMeters(4);
  public static final double INTAKE_ROLLER_DIAMETER_METERS = Units.inchesToMeters(4);

  private final Alert intakeDisconnectedAlert;
  private final Alert feederDisconnectedAlert;

  /*
   * Constructor!!! Subsystems constructors will usually take in its IO object as
   * a parameter, setting it to its own field
   * Otherwise, you just do standard setup stuff here (in this case we are setting
   * up some alerts)
   * The constructor is then called in RobotContainer, with the correct IO object
   * passed in depending on whether it is sim or real
   */
  public Roller(RollerIO io) {
    this.io = io;
    intakeDisconnectedAlert = new Alert("Intake motor disconnected.", Alert.AlertType.kError);
    feederDisconnectedAlert = new Alert("Feeder motor disconnected.", Alert.AlertType.kError);
    logCommands();
  }

  /*
   * periodic() is a special method: its a method already present in SubsystemBase
   * that we are essentially replacing
   * we use @Override to indicate that we are overriding the periodic() method in
   * SubsystemBase
   * Similar to stuff like RunCommands, the periodic() function is called every
   * robot loop (20ms)
   * Depending on how complicated the subsystem, the periodic method can be very
   * simple or very complex
   *
   */
  @Override
  public void periodic() {
    /*
     * These two lines ARE REALLY IMPORTANT
     * Essentially, .updateInputs() updates all of our current values with either
     * data from sim or from real motors
     * ...and Logger.processInputs() works similar to Logger.recordOutput(), but if
     * you pass an IOInputsAutoLogged object
     * too it, it will automatically log all of those fields instead of having to do
     * it separately!
     */
    io.updateInputs(inputs);
    Logger.processInputs("Roller", inputs);

    /*
     * Remember how we used RobotState.getInstance() getters? Thsi is where all of
     * the information in RobotState for
     * the roller subsystem is getting updated!
     * Think about why we only log the velocity of the rollers, and not maybe like
     * the current position?
     */
    RobotState.getInstance().setCoralFeederRollerRadsPerSec(inputs.angVelocityFeederRadsPerSec);
    RobotState.getInstance().setCoralIntakeRollerRadsPerSec(inputs.angVelocityIntakeRadsPerSec);
    RobotState.getInstance().setMickeyLimitSwitch(getMickeyLimitSwitch());

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/RollerCommand", this.getCurrentCommand().getName());

    intakeDisconnectedAlert.set(!inputs.intakeConnected);
    feederDisconnectedAlert.set(!inputs.feederConnected);
  }
  /*
   * You'll be in charge of making the rest of the methods!
   *
   * Usually, if a function needs to directly interact with the hardware (like
   * setting voltage),
   * calling the right IO method will suffice
   * If you want to get a value from hardware, you can use the IOAutoLoggedInputs
   * fields directly
   *
   * If you're returning a command, you should 100% start using .withName(String
   * name)!
   * You probably noticed in the periodic method that we log the current command
   * name, by using .withName you can name your commands!
   * You usually don't need creative names, remember that clarity is key, you
   * don't wanna have to check back on
   * what a command name refers too just because its named poorly
   * EX. setVoltage(double voltage) -> "Set Voltage Command" suffices
   *
   * #TODO
   * Implement the following methods:
   *
   * setIntakeVoltage(double voltage): sets the voltage of the intake motor
   * setFeederVoltage(double voltage): sets the voltage of the feeder motor
   * getMickeyLimitSwitch(): returns whether the mickey limit switch is pressed
   *
   * setIntakeMode(boolean brake): RETURNS A COMMAND that sets the intake motor to
   * either brake or coast mode depending on the boolean param
   ************************* Overloaded setVoltage methods (same name, diff param lists):
   * setVoltage(double voltage): RETURNS A COMMAND that sets both the intake and
   * feeder motors to the given voltage (volts)
   *
   * setVoltage(double voltageIntake, double voltageFeeder): RETURNS A COMMAND
   * that sets the intake and feeder motors to their respective voltages
   *
   * setVoltageUntilInterrupt(double voltageIntake, double voltageFeeder):
   * RETURNS A COMMAND that sets the intake and feeder motors to their respective
   * voltages BUT
   * when the command ends (is interrupted), sets both motors to 0V automatically
   * Hint: use .finallyDo(Runnable runnable)
   */
  public void setIntakeVoltage(double voltage) {
    io.setIntakeVoltage(voltage);
  }

  public void setFeederVoltage(double voltage) {
    io.setFeederVoltage(voltage);
  }

  public boolean getMickeyLimitSwitch() {
    return inputs.mickyMouseLimitSwitch;
  }

  // change into an instantcommand
  public Command setIntakeMode(boolean brake) {
    return this.runOnce(() -> io.setIntakeMode(brake));
  }

  public Command setVoltage(double voltage) {
    return this.run(
            () -> {
              setIntakeVoltage(voltage);
              setFeederVoltage(voltage);
            })
        .withName("Set Voltage");
  }
  // setVoltage(double voltageIntake, double voltageFeeder): RETURNS A COMMAND
  // * that sets the intake and feeder motors to their respective voltages
  public Command setVoltage(double voltageIntake, double voltageFeeder) {
    return this.run(
            () -> {
              setIntakeVoltage(voltageIntake);
              setFeederVoltage(voltageFeeder);
            })
        .withName("Set Intake and Feeder Volts");
  }
  // * RETURNS A COMMAND that sets the intake and feeder motors to their respective
  // * voltages BUT
  // * when the command ends (is interrupted), sets both motors to 0V automatically
  // * Hint: use .finallyDo(Runnable runnable)
  public Command setVoltageUntilInterrupt(double voltageIntake, double voltageFeeder) {
    return setVoltage(voltageIntake, voltageFeeder)
        .finallyDo(
            () -> {
              setIntakeVoltage(0);
              setFeederVoltage(0);
            })
        .withName("setVoltageUntilInterrupt");
  }

  public void logCommands() {
    SmartDashboard.putData("0.8/setVoltage", setVoltage(1));
    SmartDashboard.putData("0.8/setVoltage", setVoltage(1, 1));
    SmartDashboard.putData("0.8/setVoltageUntilInterrupt", setVoltageUntilInterrupt(1, 1));
  }
}

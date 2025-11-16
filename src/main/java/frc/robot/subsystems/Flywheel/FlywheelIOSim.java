package frc.robot.subsystems.Flywheel;

public class FlywheelIOSim implements FlywheelIO {
  /**
   * Make new FlywheelConstants class inside of the Constants.java (look at other ones for
   * reference) 18 : 10 gearing Two Kraken Motors 0.168 kgm^2 MOI
   */
  public FlywheelIOSim() {}

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    // #NOTE call .update on the simulation object

    // update all of the inputs in IOInputs
  }

  /**
   * @Override all of the methods in FlywheelIO.java with implementations for simulation
   */
}

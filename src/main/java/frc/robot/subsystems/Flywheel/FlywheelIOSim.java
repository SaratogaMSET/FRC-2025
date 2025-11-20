package frc.robot.subsystems.Flywheel;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants.FlywheelConstants;

public class FlywheelIOSim implements FlywheelIO {
  /**
   * Make new FlywheelConstants class inside of the Constants.java (look at other ones for
   * reference) 18 : 10 gearing Two Kraken Motors 0.168 kgm^2 MOI
   */
    FlywheelSim sim =
      new FlywheelSim(
        LinearSystemId.createFlywheelSystem(
        DCMotor.getKrakenX60(2), 
        FlywheelConstants.JKG_METERS_SQUARED,
        FlywheelConstants.GEARING),
        DCMotor.getKrakenX60(2)
    );
  public FlywheelIOSim() {}

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    // #NOTE call .update on the simulation object
    sim.update(0.02);

    // update all of the inputs in IOInputs
    inputs.voltage = sim.getInputVoltage();
    inputs.current = sim.getCurrentDrawAmps();
    inputs.angVelocityRadians = sim.getAngularVelocityRadPerSec();


  }

  /**
   * @Override all of the methods in FlywheelIO.java with implementations for simulation
   */
  @Override
  public void setVoltage(double voltage) {
    sim.setInputVoltage(voltage);
  }
}

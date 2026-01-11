package frc.robot.subsystems.Elevator;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import frc.robot.Constants.ElevatorConstants;

public class ElevatorIOSim implements ElevatorIO {
  ElevatorSim sim =
      new ElevatorSim(
          DCMotor.getFalcon500(2),
          0, //#TODO
          0, //#TODO
          0, //#TODO
          0,
          0, //#TODO
          true,
          0);

  double voltage = 0.0; //sim is stupid and doesn't let us get voltage out of it, so we need to save it


  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.positionMeters = 649; //TODO
    inputs.velocityMetersPerSec = 649; //TODO

    //TODO repeat for torque current amps and supply current amps
    inputs.torqueCurrentAmps = sim.getCurrentDrawAmps();
    inputs.supplyCurrentAmps = sim.getCurrentDrawAmps();

    inputs.tempCelsius = 0;

    sim.update(0.02);
  }

  @Override
  public void setVoltage(double voltage1) {
    this.voltage = voltage1;
    //#TODO set voltage in sim
  }

  public void setTorqueAmps(double current) {
    //#TODO System.out.println("setTorqueAmps not implemented " + current);
  }

  @Override
  public void resetEncoder() {
    //#TODO reset elevator to 0 in sim
  }
}

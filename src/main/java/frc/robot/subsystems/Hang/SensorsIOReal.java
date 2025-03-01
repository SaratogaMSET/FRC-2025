package frc.robot.subsystems.Hang;

import edu.wpi.first.wpilibj.DigitalInput;
import frc.robot.Constants;

public class SensorsIOReal implements HangIO {
  private DigitalInput limitHallEffect = new DigitalInput(Constants.Hang.LIMIT_HALL_EFFECT_PORT);
  private DigitalInput pneumaticHallEffect =
      new DigitalInput(Constants.Hang.PNEUMATIC_HALL_EFFECT_PORT);

  public SensorsIOReal() {}

  public boolean isAtLimit() {
    return (limitHallEffect.get());
  }

  public boolean pistonExtended() {
    return (pneumaticHallEffect.get());
  }
}

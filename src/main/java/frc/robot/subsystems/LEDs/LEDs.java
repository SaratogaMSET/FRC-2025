package frc.robot.subsystems.LEDs;

import com.ctre.phoenix.led.Animation;
import com.ctre.phoenix.led.CANdle;
import com.ctre.phoenix.led.CANdle.LEDStripType;
import com.ctre.phoenix.led.CANdle.VBatOutputMode;
import com.ctre.phoenix.led.CANdleConfiguration;
import com.ctre.phoenix.led.ColorFlowAnimation;
import com.ctre.phoenix.led.FireAnimation;
import com.ctre.phoenix.led.LarsonAnimation;
import com.ctre.phoenix.led.RainbowAnimation;
import com.ctre.phoenix.led.SingleFadeAnimation;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.CandlesConstants;
import org.littletonrobotics.junction.Logger;

public class LEDs extends SubsystemBase {

  public enum State {
    HAS_CORAL,
    NORMAL,
    L4,
    L3
  }

  private State state = State.NORMAL;

  public CANdle led = new CANdle(CandlesConstants.led, Constants.CAN_BUS);

  private final FireAnimation fireAnimation =
      new FireAnimation(
          1.0,
          0.75,
          CandlesConstants.STRIP_COUNT,
          1.0,
          0.3,
          false,
          CandlesConstants.STRIP_START_IDX);

  private final SingleFadeAnimation powderBlueAnimation =
      new SingleFadeAnimation(
          176,
          224,
          230,
          0,
          0.03,
          CandlesConstants.STRIP_COUNT,
          CandlesConstants.STRIP_START_IDX); // Powder blue

  private final RainbowAnimation rainbowAnimation =
      new RainbowAnimation(
          1, 1, CandlesConstants.STRIP_COUNT, false, CandlesConstants.STRIP_START_IDX);

  private final SingleFadeAnimation greenAnimation = createSingleFadeAnimation(0, 255, 0, 0);

  private final SingleFadeAnimation redAnimation = createSingleFadeAnimation(255, 0, 0, 0);

  private final LarsonAnimation blueAllianceAnimation = createLarsonAnimation(4, 2, 155, 0);

  private final LarsonAnimation redAllianceAnimation = createLarsonAnimation(199, 21, 133, 0);

  private final ColorFlowAnimation orangeFlowAnimation = createColorFlowAnimation(255, 10, 0, 0);

  public LEDs() {
    CANdleConfiguration candleConfiguration = new CANdleConfiguration();
    candleConfiguration.statusLedOffWhenActive = true;
    candleConfiguration.disableWhenLOS = false;
    candleConfiguration.stripType = LEDStripType.RGB;
    candleConfiguration.brightnessScalar = 1.0;
    candleConfiguration.vBatOutputMode = VBatOutputMode.Modulated;
    led.configAllSettings(candleConfiguration);
  }

  @Override
  public void periodic() {
    double startTime = Timer.getFPGATimestamp();

    switch (state) {
      case NORMAL:
        if (DriverStation.isDSAttached()) {
          if (DriverStation.isAutonomousEnabled()) {
            animate(fireAnimation);
          } else {
            animate(redAnimation);
          }
        } else {
          allianceAnim();
        }
        break;
      case HAS_CORAL:
        animate(greenAnimation);
        break;
      case L4:
        animate(rainbowAnimation);
        break;
      case L3:
        animate(powderBlueAnimation);
        break;
    }

    double runtimeMS = (Timer.getFPGATimestamp() - startTime) * 1000;
    Logger.recordOutput("LED Periodic Runtime", runtimeMS);
    Logger.recordOutput("LED State", state.toString());
  }

  public void clearAnimation() {
    led.clearAnimation(0);
  }

  public void animate(Animation animation) {
    led.animate(animation, 0);
  }

  public LarsonAnimation createLarsonAnimation(int r, int g, int b, int w) {
    return new LarsonAnimation(
        r,
        g,
        b,
        w,
        0.03,
        CandlesConstants.STRIP_COUNT,
        LarsonAnimation.BounceMode.Center,
        7,
        CandlesConstants.STRIP_START_IDX);
  }

  public ColorFlowAnimation createColorFlowAnimation(int r, int g, int b, int w) {
    return new ColorFlowAnimation(
        r,
        g,
        b,
        w,
        1,
        CandlesConstants.STRIP_COUNT,
        ColorFlowAnimation.Direction.Forward,
        CandlesConstants.STRIP_START_IDX);
  }

  public SingleFadeAnimation createSingleFadeAnimation(int r, int g, int b, int w) {
    return new SingleFadeAnimation(
        r, g, b, w, 0.03, CandlesConstants.STRIP_COUNT, CandlesConstants.STRIP_START_IDX);
  }

  private void allianceAnim() {
    if (DriverStation.getAlliance().isPresent()
        && DriverStation.getAlliance().get() == Alliance.Red) {
      animate(redAllianceAnimation);
    } else {
      animate(blueAllianceAnimation);
    }
  }

  public void setState(State state) {
    this.state = state;
  }

  public State getState() {
    return state;
  }

  public Command setStateCommand(State state) {
    return runOnce(() -> setState(state)).ignoringDisable(true);
  }
}

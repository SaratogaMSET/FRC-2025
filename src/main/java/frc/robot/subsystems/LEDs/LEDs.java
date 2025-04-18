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
import com.ctre.phoenix.led.StrobeAnimation;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CandlesConstants;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

public class LEDs extends SubsystemBase {

  private CANdle led1 = new CANdle(CandlesConstants.led1);

  private Debouncer visionDebounce = new Debouncer(0.2, Debouncer.DebounceType.kFalling);

  private final FireAnimation fireAnimation =
      new FireAnimation(
          1.0, 0.166, CandlesConstants.LED_COUNT, 1.0, 0.3, false, CandlesConstants.LED_OFFSET);

  private final SingleFadeAnimation powderBlueAnimation =
      new SingleFadeAnimation(
          176, 224, 230, 0, 0.03, CandlesConstants.LED_COUNT, CandlesConstants.LED_OFFSET);

  private final RainbowAnimation rainbowAnimation =
      new RainbowAnimation(1, 1, CandlesConstants.LED_COUNT, false, CandlesConstants.LED_OFFSET);

  private final SingleFadeAnimation greenAnimation = createSingleFadeAnimation(0, 255, 0, 0);

  private final SingleFadeAnimation redAnimation = createSingleFadeAnimation(255, 0, 0, 0);

  private final LarsonAnimation blueAllianceAnimation = createLarsonAnimation(0, 255, 255, 0);

  private final LarsonAnimation redAllianceAnimation = createLarsonAnimation(199, 21, 133, 0);

  public LEDs() {
    CANdleConfiguration candleConfiguration = new CANdleConfiguration();
    candleConfiguration.statusLedOffWhenActive = true;
    candleConfiguration.disableWhenLOS = false;
    candleConfiguration.stripType = LEDStripType.RGB;
    candleConfiguration.brightnessScalar = 1.0;
    candleConfiguration.vBatOutputMode = VBatOutputMode.Modulated;
    led1.configAllSettings(candleConfiguration);
  }

  @Override
  public void periodic() {
    double startTime = Timer.getFPGATimestamp();

    switch (RobotState.getInstance().getSuperStructureState()) {
      case HANG_TEST:
      case HANG_FINAL:
        animate(rainbowAnimation);
        break;
      case INTAKE_CORAL_STOP:
      case INTAKE_SPIN_BACKWARDS:
        animate(greenAnimation);
        break;
      default:
        boolean visionTargetSeen =
            visionDebounce.calculate(RobotState.getInstance().isVisionTargetSeen());
        if (visionTargetSeen
            && RobotState.getInstance().isAlignedForAutonomous()
            && DriverStation.isDisabled()) {
          animate(rainbowAnimation);
        } else if (visionTargetSeen) {
          if (Timer.getFPGATimestamp() % 0.2 < 0.05) {
            clearAnimation();
          } else {
            allianceAnimFade();
            new StrobeAnimation(0, 0, 0);
          }
        } else {
          allianceAnim();
        }
        break;
    }

    double runtimeMS = (Timer.getFPGATimestamp() - startTime) * 1000;
    Logger.recordOutput("LED Periodic Runtime", runtimeMS);
  }

  public void clearAnimation() {
    led1.clearAnimation(0);
  }

  public void animate(Animation animation) {
    led1.animate(animation, 0);
  }

  public LarsonAnimation createLarsonAnimation(int r, int g, int b, int w) {
    return new LarsonAnimation(
        r,
        g,
        b,
        w,
        0.2,
        CandlesConstants.LED_COUNT,
        LarsonAnimation.BounceMode.Center,
        14,
        CandlesConstants.LED_OFFSET);
  }

  public ColorFlowAnimation createColorFlowAnimation(int r, int g, int b, int w) {
    return new ColorFlowAnimation(
        r,
        g,
        b,
        w,
        1,
        CandlesConstants.LED_COUNT,
        ColorFlowAnimation.Direction.Forward,
        CandlesConstants.LED_OFFSET);
  }

  public SingleFadeAnimation createSingleFadeAnimation(int r, int g, int b, int w) {
    return new SingleFadeAnimation(
        r, g, b, w, 1, CandlesConstants.LED_COUNT, CandlesConstants.LED_OFFSET);
  }

  private void allianceAnim() {
    if (DriverStation.getAlliance().isPresent()
        && DriverStation.getAlliance().get() == Alliance.Red) {
      animate(redAllianceAnimation);
    } else {
      animate(blueAllianceAnimation);
    }
  }

  private void allianceAnimFade() {
    if (DriverStation.getAlliance().isPresent()
        && DriverStation.getAlliance().get() == Alliance.Red) {
      animate(new StrobeAnimation(255, 0, 0));
    } else {
      animate(new StrobeAnimation(0, 0, 255));
    }
  }
}

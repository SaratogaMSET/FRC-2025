package frc.robot.subsystems.Arm;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import edu.wpi.first.math.util.Units;
import frc.robot.Constants.CoralArmConstants;
import frc.robot.Constants.CoralStrafeConstants;
import frc.robot.RobotState;

public class ArmIOReal implements ArmIO {
  private final TalonFX armTalon;
  private final CANcoder armEncoder;

  private final TalonFX strafeTalon;
  private final CANcoder strafeEncoder;

  MotionMagicVoltage armMotionMagicVoltage = new MotionMagicVoltage(0).withSlot(0);
  MotionMagicVoltage strafeMotionMagicVoltage = new MotionMagicVoltage(0).withSlot(0);



  public ArmIOReal() {
    TalonFXConfiguration armConfig = new TalonFXConfiguration();
    armTalon = new TalonFX(CoralArmConstants.K_MOTOR_PORT);
    armEncoder = new CANcoder(CoralArmConstants.K_ENCODER_PORT);
    strafeTalon = new TalonFX(CoralArmConstants.K_MOTOR_PORT);
    strafeEncoder = new CANcoder(CoralArmConstants.K_ENCODER_PORT);

    armConfig.Slot0 = new Slot0Configs()
        .withKP(CoralArmConstants.Real.kP)
        .withKD(CoralArmConstants.Real.kD)
        .withKV(CoralArmConstants.Real.kV)
        .withKG(CoralArmConstants.Real.kG)
        .withKA(CoralArmConstants.Real.kA)
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    MotionMagicConfigs armMotionMagicConfigs = armConfig.MotionMagic;
    armMotionMagicConfigs.MotionMagicCruiseVelocity = 80; // Target cruise velocity of 80 rps
    armMotionMagicConfigs.MotionMagicAcceleration = 160; // Target acceleration of 160 rps/s (0.5 seconds)
    armMotionMagicConfigs.MotionMagicJerk = 1600; // Target jerk of 1600 rps/s/s (0.1 seconds)
    
    armTalon.getConfigurator().apply(armConfig);

    TalonFXConfiguration strafeConfig = new TalonFXConfiguration();

    strafeConfig.Slot0 = new Slot0Configs()
        .withKP(CoralStrafeConstants.Real.kP)
        .withKD(CoralStrafeConstants.Real.kD)
        .withKV(CoralStrafeConstants.Real.kV)
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);

    MotionMagicConfigs strafeMotionMagicConfigs = strafeConfig.MotionMagic;
    strafeMotionMagicConfigs.MotionMagicCruiseVelocity = 80; // Target cruise velocity of 80 rps
    strafeMotionMagicConfigs.MotionMagicAcceleration = 160; // Target acceleration of 160 rps/s (0.5 seconds)
    strafeMotionMagicConfigs.MotionMagicJerk = 1600; // Target jerk of 1600 rps/s/s (0.1 seconds)
    strafeTalon.getConfigurator().apply(strafeConfig);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    inputs.armRad = Units.rotationsToRadians(armTalon.getPosition().getValueAsDouble());
    inputs.armRadPerSec = Units.rotationsToRadians(armTalon.getVelocity().getValueAsDouble());
    inputs.armVoltage = armTalon.getMotorVoltage().getValueAsDouble();
    inputs.armCurrent = armTalon.getStatorCurrent().getValueAsDouble();

    inputs.strafeMeters = RobotState.rotationsToMetersElevator(strafeTalon.getPosition().getValueAsDouble(), CoralStrafeConstants.DRUM_RADIUS_METERS);
    inputs.strafeMetersPerSec = RobotState.rotationsToMetersElevator(strafeTalon.getVelocity().getValueAsDouble(), CoralStrafeConstants.DRUM_RADIUS_METERS);
    
    inputs.strafeVoltage = strafeTalon.getMotorVoltage().getValueAsDouble();
    inputs.strafeCurrent = strafeTalon.getStatorCurrent().getValueAsDouble();
  }

  @Override
  public void setProfiled(double armTarget, double strafeTarget) {
    setProfiled(armTarget, 0,  strafeTarget, 0);
  }

  @Override
  public void setProfiled(double armTarget, double additionalVoltageArm, double strafeTarget, double additionalVoltageStrafe) {
    armTarget = Units.radiansToRotations(armTarget);
    // TODO: figure out how to convert strafeTarget to rotations from meters
    strafeTarget = RobotState.metersToRotationsElevator(strafeTarget, CoralStrafeConstants.DRUM_RADIUS_METERS); 
    armTalon.setControl(armMotionMagicVoltage.withPosition(armTarget).withFeedForward(additionalVoltageArm));
    strafeTalon.setControl(strafeMotionMagicVoltage.withPosition(strafeTarget).withFeedForward(additionalVoltageStrafe));
  }

  @Override
  public void setVoltage(double armVoltage, double strafeVoltage) {
    armTalon.setVoltage(armVoltage);
    strafeTalon.setVoltage(strafeVoltage);
  }

  @Override
  public void setArmVoltage(double armVoltage) {
    armTalon.setVoltage(armVoltage);
  }

  @Override
  public void setStrafeVoltage(double strafeVoltage) {
    strafeTalon.setVoltage(strafeVoltage);
  }
}

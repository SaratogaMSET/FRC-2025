package frc.robot.subsystems.Algae.AlgaePivot;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.subsystems.Algae.AlgaePivot.AlgaePivotIO.AlgaePivotIOInputs;
import frc.robot.util.EqualsUtil;
import frc.robot.util.LoggedTunableNumber;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class AlgaePivotSubsystem extends SubsystemBase {
  private final AlgaePivotIO algaePivotIO;

  private final AlgaePivotVisualizer visualizer;

  private final AlgaePivotIOInputsAutoLogged algaePivotInputs = new AlgaePivotIOInputsAutoLogged();

  private static final LoggedTunableNumber PIVOT_KP_SIM =
      new LoggedTunableNumber("/pivotKP", Constants.AlgaeConstants.AlgaePivot.Sim.kP);
  private static final LoggedTunableNumber PIVOT_KI_SIM =
      new LoggedTunableNumber("/pivotKI", Constants.AlgaeConstants.AlgaePivot.Sim.kI);
  private static final LoggedTunableNumber PIVOT_KD_SIM =
      new LoggedTunableNumber("/pivotD", Constants.AlgaeConstants.AlgaePivot.Sim.kD);
  private static final LoggedTunableNumber PIVOT_KS_SIM =
      new LoggedTunableNumber("/pivotKS", Constants.AlgaeConstants.AlgaePivot.Sim.kS);
  private static final LoggedTunableNumber PIVOT_KV_SIM =
      new LoggedTunableNumber("/pivotKV", Constants.AlgaeConstants.AlgaePivot.Sim.kV);
  private static final LoggedTunableNumber PIVOT_KG_SIM =
      new LoggedTunableNumber("/pivotKG", Constants.AlgaeConstants.AlgaePivot.Sim.kG);

  private ProfiledPIDController algaePivotController;
  private ArmFeedforward algaePivotff;

  private double goalPositionRadians = 0;
  private double currentEffort = 0;

  public AlgaePivotSubsystem(AlgaePivotIO algaePivotIO) {
    this.algaePivotIO = algaePivotIO;

    visualizer = new AlgaePivotVisualizer(this);

    this.algaePivotController =
        new ProfiledPIDController(
            PIVOT_KP_SIM.get(), PIVOT_KI_SIM.get(), PIVOT_KD_SIM.get(), new Constraints(100, 100));
    algaePivotController.enableContinuousInput(-Math.PI, Math.PI);

    if (Robot.isSimulation()) {
      this.algaePivotff =
          new ArmFeedforward(PIVOT_KS_SIM.get(), PIVOT_KG_SIM.get(), PIVOT_KV_SIM.get());
    } else {
      // TODO: Add Real Sim Values
      this.algaePivotff =
          new ArmFeedforward(PIVOT_KS_SIM.get(), PIVOT_KG_SIM.get(), PIVOT_KV_SIM.get());
    }
  }

  public AlgaePivotIOInputs inputs() {
    return algaePivotInputs;
  }

  @Override
  public void periodic() {
    algaePivotIO.updateAlgaePivotInputs(algaePivotInputs);
    Logger.processInputs("AlgaePivot", algaePivotInputs);

    visualizer.periodic();

    Logger.recordOutput("goalPositionDegrees", Units.radiansToDegrees(goalPositionRadians));
    Logger.recordOutput("goalPositionRadians", goalPositionRadians);

    Logger.recordOutput("Arm Effort", currentEffort);

    Logger.recordOutput(
        "Error Degrees",
        Units.radiansToDegrees(goalPositionRadians)
            - Units.radiansToDegrees(algaePivotInputs.currentAngleRad));

    updateControllers();

    if (this.getCurrentCommand() != null)
      Logger.recordOutput("CurrentCommands/AlgaePivotCommand", this.getCurrentCommand().getName());
  }

  private void updateControllers() {
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () ->
            algaePivotController.setPID(PIVOT_KP_SIM.get(), PIVOT_KI_SIM.get(), PIVOT_KD_SIM.get()),
        PIVOT_KP_SIM,
        PIVOT_KI_SIM,
        PIVOT_KD_SIM);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        () ->
            algaePivotff =
                new ArmFeedforward(PIVOT_KS_SIM.get(), PIVOT_KG_SIM.get(), PIVOT_KV_SIM.get()),
        PIVOT_KS_SIM,
        PIVOT_KG_SIM,
        PIVOT_KV_SIM);
  }

  public double calculatePID(DoubleSupplier armDegrees) {
    goalPositionRadians = Units.degreesToRadians(armDegrees.getAsDouble());

    double pid =
        algaePivotController.calculate(algaePivotInputs.currentAngleRad, goalPositionRadians);
    double ff =
        algaePivotff.calculate(
            algaePivotInputs.currentAngleRad, algaePivotInputs.velocityRadPerSec);

    Logger.recordOutput("ArmPID", pid);
    Logger.recordOutput("ArmFF", ff);

    currentEffort = pid + ff;

    // algaePivotController.reset(
    //     algaePivotInputs.currentAngleRad, algaePivotInputs.velocityRadPerSec);

    algaePivotController.setGoal(goalPositionRadians);

    return pid + ff;
  }

  public Command setArmPosition(DoubleSupplier armDegrees) {
    return this.run(() -> algaePivotIO.setVoltage(calculatePID(armDegrees)))
        .until(
            () ->
                EqualsUtil.epsilonEquals(
                    Units.radiansToDegrees(algaePivotInputs.currentAngleRad),
                    armDegrees.getAsDouble(),
                    1.0));
  }

  public Command holdArmPosition() {
    return run(
        () ->
            algaePivotIO.setVoltage(
                calculatePID(() -> Units.radiansToDegrees(goalPositionRadians))));
  }
}

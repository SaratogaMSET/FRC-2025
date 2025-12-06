package frc.robot.subsystems.Algae.AlgaeClaw;

public class AlgaeClawSubsystem {
    public class ClawSubsystem extends SubsystemBase {
      private static final double launchSpeedRight = Constants.Claw.SHOOT_SPEED;
      private static final double launchSpeedLeft = Constants.Claw.SHOOT_SPEED;
      private static final double intakeSpeedRight = -1.0;
      private static final double intakeSpeedLeft = -1.0;
    
      private static boolean rightSetpointReached = false;
      private static boolean leftSetpointReached = false;
    
      // private static final double launchDelay = 1.0;
    
      private final SimpleMotorFeedforward leftClawff;
      private final PIDController leftClawController;
      private final SimpleMotorFeedforward rightClawff;
      private final PIDController rightClawController;
    
      private final ClawIO io;
      private final ClawIOInputsAutoLogged inputs = new ClawIOInputsAutoLogged();
    
      public ClawSubsystem(ClawIO io) {
        this.io = io;
    
        this.leftClawController = new PIDController(Claw.kP, Claw.kI, Claw.kD);
        this.leftClawff = new SimpleMotorFeedforward(Claw.kS, Claw.kV, Claw.kA);
        this.rightClawController = new PIDController(Claw.kP, Claw.kI, Claw.kD);
        this.rightClawff = new SimpleMotorFeedforward(Claw.kS, Claw.kV, Claw.kA);
      }
    
      public double calculateLinearVelocityMPS(double velocityRadPerSec) {
        return velocityRadPerSec * Claw.WHEEL_RADIUS_METERS;
      }
    
      public double leftCalculateEffort(double currentVelocity, double velocitySetpoint) {
        double clawEffort = this.leftClawController.calculate(currentVelocity, velocitySetpoint);
        double clawfeedforward =
            this.leftClawff.calculateWithVelocities(currentVelocity, velocitySetpoint);
    
        clawEffort += clawfeedforward;
    
        return clawEffort;
      }
    
      public double rightCalculateEffort(double currentVelocity, double velocitySetpoint) {
        double clawEffort = this.rightClawController.calculate(currentVelocity, velocitySetpoint);
        double clawfeedforward =
            this.rightClawff.calculateWithVelocities(currentVelocity, velocitySetpoint);
    
        clawEffort += clawfeedforward;
    
        return clawEffort;
      }
    
      @Override
      public void periodic() {
        io.updateInputs(inputs);
        Logger.recordOutput(
            "Current VelocityMPS Right", calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec));
        Logger.recordOutput(
            "Current VelocityMPS Left", calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec));
        Logger.processInputs("AlgaeClaw", inputs);
        Logger.recordOutput("Right Setpoint Reached", rightSetpointReached);
        Logger.recordOutput("Left Setpoint Reached", leftSetpointReached);
        Logger.recordOutput("MOI", Constants.Claw.CLAW_MOI);
    
        if (this.getCurrentCommand() != null)
          Logger.recordOutput("CurrentCommands/AlgaeClawCommand", this.getCurrentCommand().getName());
      }
    
      public void setVoltages(double voltageLeft, double voltageRight) {
        io.setLeftVoltage(voltageLeft);
        io.setRightVoltage(voltageRight);
      }
    
      public Command setVoltageState(Supplier<Double> voltageLeft, Supplier<Double> voltageRight) {
        return this.run(() -> setVoltages(voltageLeft.get(), voltageRight.get()));
      }
    
      public boolean atSetpointVelocity(
          double leftCurrentVelocity,
          double leftSetpoint,
          double rightCurrentVelocity,
          double rightSetpoint) {
        if (EqualsUtil.epsilonEquals(rightCurrentVelocity, rightSetpoint, 0.01)
            && EqualsUtil.epsilonEquals(leftCurrentVelocity, leftSetpoint, 0.01)) {
          rightSetpointReached = true;
          leftSetpointReached = true;
          return true;
        } else {
          return false;
        }
      }
    
      public Command stopMotorsCommand() {
        return new InstantCommand(
            () -> {
              rightSetpointReached = false;
              leftSetpointReached = false;
              setVoltages(0, 0);
            });
      }
    
      public void shootClampPiston() {
        io.setClampPistonState(Value.kForward);
      }
    
      public void resetClampPiston() {
        io.setClampPistonState(Value.kReverse);
      }
    
      public void shootLaunchPiston() {
        io.setClampPistonState(Value.kForward);
      }
    
      public void resetLaunchPiston() {
        io.setLaunchPistonState(Value.kReverse);
      }
    
      public Command simRunIntakeCommand() {
        return Commands.sequence(
                setVoltageState(() -> intakeSpeedLeft, () -> intakeSpeedRight)
                    .withTimeout(Time.ofBaseUnits(0.3, Second)),
                AlgaeVisualizer.takeAlgae(),
                runOnce(
                    () -> {
                      shootClampPiston();
                    }))
            .andThen(stopMotorsCommand());
      }
    
      public Command runIntakeCommand() {
        return Commands.sequence(
                setVoltageState(() -> intakeSpeedLeft, () -> intakeSpeedRight)
                    .withTimeout(Time.ofBaseUnits(0.3, Second)),
                new RepeatCommand(new InstantCommand()).until(() -> io.getBeamBreakState() == (false)),
                runOnce(
                    () -> {
                      shootClampPiston();
                    }))
            .andThen(stopMotorsCommand());
      }
    
      /** Returns a command that intakes a algae. */
      public Command simIntakeCommand() {
        return new ConditionalCommand(
            stopMotorsCommand(), simRunIntakeCommand(), () -> AlgaeVisualizer.hasAlgae());
      }
    
      public Command intakeCommand() {
        return new ConditionalCommand(
            stopMotorsCommand(), runIntakeCommand(), () -> !io.getBeamBreakState());
      }
    
      public Command simRunLauncherCommand(double gravity, double elevatorHeight) {
        return Commands.sequence(
                setVoltageState(
                        () ->
                            leftCalculateEffort(
                                calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec),
                                launchSpeedLeft),
                        () ->
                            rightCalculateEffort(
                                calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec),
                                launchSpeedRight))
                    .until(
                        () ->
                            atSetpointVelocity(
                                calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec),
                                    launchSpeedLeft,
                                calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec),
                                    launchSpeedRight)),
                runOnce(
                    () -> {
                      resetClampPiston();
                      shootLaunchPiston();
                    }),
                AlgaeVisualizer.shoot(gravity, elevatorHeight))
            .finallyDo(
                () -> {
                  resetLaunchPiston();
                })
            .andThen(stopMotorsCommand());
      }
    
      public Command runLauncherCommand(double gravity) {
        return Commands.sequence(
                setVoltageState(
                        () ->
                            leftCalculateEffort(
                                calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec),
                                launchSpeedLeft),
                        () ->
                            rightCalculateEffort(
                                calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec),
                                launchSpeedRight))
                    .until(
                        () ->
                            atSetpointVelocity(
                                calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec),
                                    launchSpeedLeft,
                                calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec),
                                    launchSpeedRight)),
                runOnce(
                    () -> {
                      resetClampPiston();
                      shootLaunchPiston();
                    }),
                new RepeatCommand(new InstantCommand()).until(() -> io.getBeamBreakState() == (true)))
            .finallyDo(
                () -> {
                  resetLaunchPiston();
                })
            .andThen(stopMotorsCommand());
      }
    
      /** Returns a command that launches a algae. */
      public Command simLaunchCommand(double gravity, double elevatorHeight) {
        return new ConditionalCommand(
            simRunLauncherCommand(gravity, elevatorHeight),
            stopMotorsCommand(),
            () -> AlgaeVisualizer.hasAlgae());
      }
    
      public Command launchCommand(double gravity) {
        return new ConditionalCommand(
            runLauncherCommand(gravity), stopMotorsCommand(), () -> io.getBeamBreakState());
      }
    
      public Command simRunLinearLauncherCommand(double elevatorHeight) {
        return Commands.sequence(
                setVoltageState(
                        () ->
                            leftCalculateEffort(
                                calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec),
                                launchSpeedLeft),
                        () ->
                            rightCalculateEffort(
                                calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec),
                                launchSpeedRight))
                    .until(
                        () ->
                            atSetpointVelocity(
                                calculateLinearVelocityMPS(inputs.leftVelocityRadPerSec),
                                    launchSpeedLeft,
                                calculateLinearVelocityMPS(inputs.rightVelocityRadPerSec),
                                    launchSpeedRight)),
                runOnce(
                    () -> {
                      resetClampPiston();
                      shootLaunchPiston();
                    }),
                AlgaeVisualizer.linearShoot(elevatorHeight))
            .finallyDo(
                () -> {
                  resetLaunchPiston();
                })
            .andThen(stopMotorsCommand());
      }
    
      /** Returns a command that launches a algae. */
      public Command simLinearLaunchCommand(double elevatorHeight) {
        return new ConditionalCommand(
            simRunLinearLauncherCommand(elevatorHeight),
            stopMotorsCommand(),
            () -> AlgaeVisualizer.hasAlgae());
      }
    
      public Command simRunPreLoad() {
        return new InstantCommand(
            () -> {
              shootClampPiston();
              AlgaeVisualizer.setHasAlgae(true);
            });
      }
    
      public Command simPreLoad() {
        return new ConditionalCommand(
            stopMotorsCommand(), simRunPreLoad(), () -> AlgaeVisualizer.hasAlgae());
      }
    }    
}

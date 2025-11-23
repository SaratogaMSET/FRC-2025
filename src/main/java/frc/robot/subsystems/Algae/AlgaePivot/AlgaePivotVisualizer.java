package frc.robot.subsystems.Algae.AlgaePivot;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.Constants.AlgaeConstants.AlgaePivot;

public class AlgaePivotVisualizer {
    private final LoggedMechanism2d panel;
    private final LoggedMechanismRoot2d root;
    private final LoggedMechanismLigament2d algaePivot;
    private final AlgaePivotSubsystem algaePivotSubsystem;

    public AlgaePivotVisualizer(AlgaePivotSubsystem algaePivot){
        this.algaePivotSubsystem = algaePivot;
        this.panel = new LoggedMechanism2d(4, 4);
        this.root =
            panel.getRoot(
                "algaePivot", 
                Units.inchesToMeters(AlgaePivot.ROOT_X_INCHES), 
                Units.inchesToMeters(AlgaePivot.ROOT_Y_INCHES));
        this.algaePivot = 
            root.append(
               new LoggedMechanismLigament2d(
                "algaePivot", 
                Units.inchesToMeters(AlgaePivot.LENGTH), 
                0),
                6,
                new Color8Bit(Color.kAliceBlue)
                
            );

            @Override
            public void periodic(){
                double algaePivotCurrentAngleDegrees = algaePivotSubsystem.inputs().currentAngleDegrees();

                this.algaePivot.setAngle(algaePivotCurrentAngleDegrees);
                Logger.recordOutput("algaePivotAngleDegrees", algaePivotCurrentAngleDegrees);

                Logger.recordOutput("AlgaePivot Simulation", panel);
                
            }
    }


    
}

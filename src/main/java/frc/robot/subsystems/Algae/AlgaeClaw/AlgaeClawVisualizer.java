import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.FieldConstants;

public class AlgaeClawVisualizer {
    private static final Translation3d blueBarge = FieldConstants.Barge.blueBarge;
    private static final Translation3d redBarge = FieldConstants.Barge.redBarge;
    private static final double shotSpeed = Constants.Claw.SHOOT_SPEED;
    static Supplier<Pose2d> robotPoseSupplier = () -> new Pose2d();
    static boolean isShooting = false;
}
package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

public class VisionConstats {

    private VisionConstats() {
    }

    public static final String NOME_LIMELIGHT = "limelight-federal";

    public static final Transform3d ROBO_PARA_CAMERA = new Transform3d(0.06,0.20,0.62, new Rotation3d(0.0, Math.toRadians(-15), 0.0));

    public static final double MAX_AMBIGUIDADE = 0.3;
    public static final double MAX_ERRO_Z = 0.75;

    public static final double DESVIO_LINEAR_BASE = 0.02;
    public static final double DESVIO_ANGULAR_BASE = 0.06;

    public static final double FATOR_LINEAR_MEGATAG2 = 0.5;
    public static final double FATOR_ANGULAR_MEGATAG2 = Double.POSITIVE_INFINITY;
}

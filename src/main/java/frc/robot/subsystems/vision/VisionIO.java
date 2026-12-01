package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;

public interface VisionIO {

    class VisionIoinputs {
        public boolean conectado = false;
        public ObservacaoAlvo ultimoAlvo = new ObservacaoAlvo(Rotation2d.kZero,Rotation2d.kZero);
        public ObservacaoPose[] ObservacaoPose = new ObservacaoPose[0];
        public int[] idsTags = new int[0];
    }
    
    record ObservacaoAlvo(Rotation2d tx, Rotation2d ty) {}

    record ObservacaoPose(double horario,Pose3d pose,double ambiguidade,int quatidadeTags, double distanciaMediaTags,TipoObservacao tipo) {}

    enum TipoObservacao {
        MEGATAG_2,
        MEGATAG_1
    }

    default void updateInputs(VisionIoinputs inputs) {}
}

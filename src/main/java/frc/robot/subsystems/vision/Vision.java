package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.simulation.FieldConstants;
import frc.robot.subsystems.vision.VisionIO.ObservacaoPose;
import frc.robot.subsystems.vision.VisionIO.TipoObservacao;
import frc.robot.subsystems.vision.VisionIO.VisionIoinputs;

public class Vision extends SubsystemBase{

    @FunctionalInterface
    public interface ConsumidorVisao {
        void aceitar(Pose2d pose, double horario, Matrix<N3, N1> desvios);
    }

    private final ConsumidorVisao consumidor;
    private final VisionIO io;
    private final VisionIoinputs inputs = new VisionIoinputs();

    private final StructArrayPublisher<Pose3d> tagsAccepted = publicator("Visao/PosesAceitas");
    private final StructArrayPublisher<Pose3d> tagsViewPub = publicator("Visao/TagsVistas");
    private final StructArrayPublisher<Pose3d> tagsRepeated = publicator("Visao/PosesRejeitadas");

    public Vision(ConsumidorVisao consumidor, VisionIO io) {
        this.consumidor = consumidor;
        this.io = io;
    }

    private final static StructArrayPublisher<Pose3d> publicator(String nome) {
        return NetworkTableInstance.getDefault().getStructArrayTopic(nome, Pose3d.struct).publish();
    }

    public Rotation2d getTargetX() {
        return inputs.ultimoAlvo.tx();
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        SmartDashboard.putBoolean("VisaoConectada", inputs.conectado);

        List<Pose3d> TagsView = new ArrayList<>();
        for(int id : inputs.idsTags) {
            FieldConstants.tags.getTagPose(id).ifPresent(TagsView::add);
        }

        List<Pose3d> aceitas = new ArrayList<>();
        List<Pose3d> rejeitas = new ArrayList<>();

        for(ObservacaoPose obs : inputs.ObservacaoPose) {
            if (rejeitar(obs)) {
                rejeitas.add(obs.pose());
                continue;
            }
            aceitas.add(obs.pose());

            double fator = Math.pow(obs.distanciaMediaTags(), 2 / obs.quatidadeTags());
            double desvioLinear = VisionConstats.DESVIO_LINEAR_BASE * fator;
            double desvioAngular = VisionConstats.DESVIO_ANGULAR_BASE * fator;
            if (obs.tipo() == TipoObservacao.MEGATAG_2) {
                desvioAngular *= VisionConstats.FATOR_ANGULAR_MEGATAG2;
                desvioLinear *= VisionConstats.FATOR_LINEAR_MEGATAG2;
            }

            consumidor.aceitar(obs.pose().toPose2d(), obs.horario(), VecBuilder.fill(desvioLinear,desvioLinear,desvioAngular));
        }
        
        tagsViewPub.set(TagsView.toArray(new Pose3d[0]));
        tagsAccepted.set(aceitas.toArray(new Pose3d[0]));
        tagsRepeated.set(rejeitas.toArray(new Pose3d[0]));
    }

    private boolean rejeitar(ObservacaoPose obs) {
        return obs.quatidadeTags() == 0
        || (obs.quatidadeTags() == 1 && obs.ambiguidade() > VisionConstats.MAX_AMBIGUIDADE)
        || Math.abs(obs.pose().getZ()) > VisionConstats.MAX_ERRO_Z
        || obs.pose().getX() < 0.0
        || obs.pose().getX() > FieldConstants.FIELD_LENGTH_METERS
        || obs.pose().getY() < 0.0
        || obs.pose().getY() > FieldConstants.FIELD_WIDTH_METERS;
    }
}


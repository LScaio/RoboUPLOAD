package frc.robot.commands;

import java.util.List;
import java.util.Set;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.simulation.FieldConstants;
import frc.robot.subsystems.drive.Drive;

public class Alinhar {

    private static final PathConstraints LIMITS = new PathConstraints(1.5, 1.5, Math.toRadians(270), Math.toRadians(540));

    private Alinhar() {}
 
    public static Pose2d poseDeParada(int idTag,double distanciaMetros) {
        Pose2d tag = FieldConstants.tags.getTagPose(idTag).orElseThrow().toPose2d();
        return tag.transformBy(new Transform2d(distanciaMetros, 0.0, Rotation2d.k180deg));
    }
    
    public static Command comTag(Drive tracao, int idTag, double distanciaMetros) {
        return Commands.defer(() -> {
            Pose2d parada = poseDeParada(idTag, distanciaMetros);
            Pose2d atual = tracao.getPose();
            Rotation2d direcao = parada.getTranslation().minus(atual.getTranslation()).getAngle();

            PathPlannerPath caminho = new PathPlannerPath(PathPlannerPath.waypointsFromPoses(new Pose2d(atual.getTranslation(), direcao), parada),LIMITS, null, new GoalEndState(0.0, parada.getRotation()));
            caminho.preventFlipping = true;

            return Commands.sequence(new GirarPara(tracao, direcao.getDegrees()).withTimeout(3),AutoBuilder.followPath(caminho), new GirarPara(tracao, parada.getRotation().getDegrees()).withTimeout(3));
        }, Set.of(tracao));
    }

    public static Command comPose(Drive tracao, Supplier<Pose2d> target) {
        return Commands.defer(() -> {
            Pose2d parada = target.get();
            Pose2d atual = tracao.getPose();
            Rotation2d direcao = parada.getTranslation().minus(atual.getTranslation()).getAngle();

            PathPlannerPath caminho = new PathPlannerPath(PathPlannerPath.waypointsFromPoses(new Pose2d(atual.getTranslation(), direcao), parada), LIMITS, null, new GoalEndState(0.0, parada.getRotation()));
            caminho.preventFlipping = true;
            return Commands.sequence(new GirarPara(tracao, direcao.getDegrees()).withTimeout(3), AutoBuilder.followPath(caminho),  new GirarPara(tracao, parada.getRotation().getDegrees()).withTimeout(3));
        }, Set.of(tracao));
    }

    public static Command Closer(Drive tracao, List<Pose2d> target) {
        return comPose(tracao, () -> tracao.getPose().nearest(target));
    }
}

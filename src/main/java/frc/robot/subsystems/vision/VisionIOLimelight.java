package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.RobotController;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;

public class VisionIOLimelight implements VisionIO {

  private final Supplier<Rotation2d> anguloRobo;

  private final DoubleArrayPublisher orientacaoPub;
  private final DoubleSubscriber latenciaSub;
  private final DoubleSubscriber txSub;
  private final DoubleSubscriber tySub;
  private final DoubleArraySubscriber megatag2Sub;

  public VisionIOLimelight(String nome, Supplier<Rotation2d> anguloRobo) {
    this.anguloRobo = anguloRobo;
    NetworkTable tabela = NetworkTableInstance.getDefault().getTable(nome);

    orientacaoPub = tabela.getDoubleArrayTopic("robot_orientation_set").publish();
    latenciaSub = tabela.getDoubleTopic("tl").subscribe(0.0);
    txSub = tabela.getDoubleTopic("tx").subscribe(0.0);
    tySub = tabela.getDoubleTopic("ty").subscribe(0.0);
    megatag2Sub = tabela.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[] {});
  }

  @Override
  public void updateInputs(VisionIoinputs inputs) {
    inputs.conectado = latenciaSub.getLastChange() != 0 && (RobotController.getFPGATime() - latenciaSub.getLastChange()) / 1000.0 < 250;

    inputs.ultimoAlvo = new ObservacaoAlvo(Rotation2d.fromDegrees(txSub.get()), Rotation2d.fromDegrees(tySub.get()));

    orientacaoPub.set(new double[] {anguloRobo.get().getDegrees(), 0, 0, 0, 0, 0});
    NetworkTableInstance.getDefault().flush();

    Set<Integer> ids = new HashSet<>();
    List<ObservacaoPose> observacoes = new ArrayList<>();
    lerFila(megatag2Sub, TipoObservacao.MEGATAG_2, ids, observacoes);

    inputs.ObservacaoPose = observacoes.toArray(new ObservacaoPose[0]);
    inputs.idsTags = ids.stream().mapToInt(Integer::intValue).toArray();
  }

  private static void lerFila(DoubleArraySubscriber sub, TipoObservacao tipo,
    Set<Integer> ids, List<ObservacaoPose> observacoes) {
    for (var amostra : sub.readQueue()) {
      double[] v = amostra.value;
      if (v.length < 11) continue;

      for (int i = 11; i < v.length; i += 7) {
        ids.add((int) v[i]);
      }

      double horario = amostra.timestamp * 1e-6 - v[6] * 1e-3;
      Pose3d pose = new Pose3d(v[0], v[1], v[2], new Rotation3d(Math.toRadians(v[3]), Math.toRadians(v[4]), Math.toRadians(v[5])));
      double ambiguidade = (tipo == TipoObservacao.MEGATAG_1 && v.length >= 18) ? v[17] : 0.0;

      observacoes.add(new ObservacaoPose(horario, pose, ambiguidade, (int) v[7], v[9], tipo));
    }
  }
}
package frc.robot.simulation;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.FieldConstants;

import java.util.List;


public class ArenaFisica {

  private static final double RAIO_ROBO_METROS = 0.45;

  private record Caixa(String nome, double xMin, double yMin, double xMax, double yMax) {}

  private final List<Caixa> solidos;

  public ArenaFisica() {

    Caixa mesaAzul = new Caixa("MESA Azul", 0.0, 2.50, 0.60, 4.50);
    Caixa docaAzul = new Caixa("DOCA Azul", 0.60, 0.0, 2.60, 0.60);

    solidos = List.of(
        mesaAzul, espelhar(mesaAzul, "MESA Vermelha"),
        docaAzul, espelhar(docaAzul, "DOCA Vermelha"));
  }

  private static Caixa espelhar(Caixa c, String nome) {
    double comprimento = FieldConstants.FIELD_LENGTH_METERS;
    return new Caixa(nome, comprimento - c.xMax(), c.yMin(), comprimento - c.xMin(), c.yMax());
  }


  public Pose2d corrigir(Pose2d pose) {
    Translation2d permitido = empurrarParaFora(pose.getX(), pose.getY(), RAIO_ROBO_METROS);
    return new Pose2d(permitido, pose.getRotation());
  }

 
  public Translation2d empurrarParaFora(double x, double y, double raio) {
    double comprimento = FieldConstants.FIELD_LENGTH_METERS;
    double largura = FieldConstants.FIELD_WIDTH_METERS;

    x = MathUtil.clamp(x, raio, comprimento - raio);
    y = MathUtil.clamp(y, raio, largura - raio);

    for (Caixa c : solidos) {
      double px = MathUtil.clamp(x, c.xMin(), c.xMax());
      double py = MathUtil.clamp(y, c.yMin(), c.yMax());
      double dx = x - px;
      double dy = y - py;
      double d = Math.hypot(dx, dy);

      if (d < raio && d > 1e-6) {
        
        double empurrao = raio - d;
        x += dx / d * empurrao;
        y += dy / d * empurrao;
      } else if (d <= 1e-6) {
        
        double sairEsquerda = c.xMin() > 0.0 ? x - c.xMin() : Double.MAX_VALUE;
        double sairDireita = c.xMax() < comprimento ? c.xMax() - x : Double.MAX_VALUE;
        double sairBaixo = c.yMin() > 0.0 ? y - c.yMin() : Double.MAX_VALUE;
        double sairCima = c.yMax() < largura ? c.yMax() - y : Double.MAX_VALUE;
        double menor = Math.min(Math.min(sairEsquerda, sairDireita), Math.min(sairBaixo, sairCima));

        if (menor == sairEsquerda) x = c.xMin() - raio;
        else if (menor == sairDireita) x = c.xMax() + raio;
        else if (menor == sairBaixo) y = c.yMin() - raio;
        else y = c.yMax() + raio;
      }
    }
    return new Translation2d(x, y);
  }
}

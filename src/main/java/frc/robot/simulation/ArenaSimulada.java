package frc.robot.simulation;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.FieldConstants;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import frc.robot.subsystems.endEffector.EndEffectorIOSim;


public class ArenaSimulada {

  
  private static final double ALTURA_BLOCO = 0.127;
  private static final double RAIO_BLOCO = 0.08; 

  
  private static final double ROBO_TRAS = -0.315;
  private static final double ROBO_FRENTE = 0.439; 
  private static final double ROBO_MEIA_LARGURA = 0.35;

  
  private static final double INTAKE_X_MIN = 0.39;
  private static final double INTAKE_X_MAX = 0.60;
  private static final double INTAKE_MEIA_LARGURA = 0.25;
  private static final double ELEVADOR_EMBAIXO = 0.03; 
  private static final int CAPACIDADE = 3; 
  
  
  private static final double CAIXA_X = 0.057;
  private static final double CAIXA_Y = -0.062;
  private static final double CAIXA_FUNDO_Z = 0.577;

  
  private static final int PONTOS_MESA = 1;
  private static final int PONTOS_DOCA = 1;

  private EndEffectorIOSim endEffectorSim = null;

  public void setEndEffectorSim(EndEffectorIOSim endEffectorSim) {
  this.endEffectorSim = endEffectorSim;
  }
  
  private static class Bloco {
    double x, y, z, giro;
    boolean empurradoPeloRobo; 

    Bloco(double x, double y, double z, double giro) {
      this.x = x;
      this.y = y;
      this.z = z;
      this.giro = giro;
    }

    Pose3d pose() {
      return new Pose3d(x, y, z, new Rotation3d(0, 0, giro));
    }
  }

  
  private record Baia(String nome, double xMin, double yMin, double xMax, double yMax,
      double altura, int pontos) {

    boolean contem(double x, double y) {
      return x >= xMin && x <= xMax && y >= yMin && y <= yMax;
    }

    double centroX() {
      return (xMin + xMax) / 2;
    }

    double centroY() {
      return (yMin + yMax) / 2;
    }
  }

  private final Supplier<Pose2d> poseRobo; 
  private final DoubleSupplier alturaElevador; 
  private final DoubleSupplier extensaoBraco; 

  private final ArenaFisica fisica = new ArenaFisica();
  private final List<Bloco> noChao = new ArrayList<>();
  private final List<Bloco> naCaixa = new ArrayList<>();
  private final List<Bloco> pontuados = new ArrayList<>();
  private final List<Baia> baias = new ArrayList<>();

  private boolean intakeLigado = false;
  private int pontos = 0;

  public ArenaSimulada(Supplier<Pose2d> poseRobo, DoubleSupplier alturaElevador,
      DoubleSupplier extensaoBraco) {
    this.poseRobo = poseRobo;
    this.alturaElevador = alturaElevador;
    this.extensaoBraco = extensaoBraco;

    
    double[] colunasX = {2.55, 3.20, 3.85, 4.50};
    for (int linha = 0; linha < 8; linha++) {
      for (double x : colunasX) {
        noChao.add(new Bloco(x, 2.05 + 0.40 * linha, ALTURA_BLOCO / 2, 0.0));
      }
    }

    
    double comprimento = FieldConstants.FIELD_LENGTH_METERS;
    for (double y : new double[] {2.836, 3.502, 4.166}) {
      baias.add(new Baia("MESA Azul", 0.10, y - 0.33, 0.60, y + 0.33,
          FieldConstants.HEIGHT_TABLE_METERS, PONTOS_MESA));
      baias.add(new Baia("MESA Vermelha", comprimento - 0.60, y - 0.33, comprimento - 0.10, y + 0.33,
          FieldConstants.HEIGHT_TABLE_METERS, PONTOS_MESA));
    }
     double meiaBaiaDoca = 0.244;
    for (double x : FieldConstants.POSES_DOCK_BLUE_X) {
      baias.add(new Baia("DOCA Azul", x - meiaBaiaDoca, 0.045, x + meiaBaiaDoca, FieldConstants.POSE_DOCK_Y,
          FieldConstants.HEIGHT_DOCK_METERS, PONTOS_DOCA));
    }
    for (double x : FieldConstants.POSES_DOCK_RED_X) {
      baias.add(new Baia("DOCA Vermelha", x - meiaBaiaDoca, 0.045, x + meiaBaiaDoca, FieldConstants.POSE_DOCK_Y,
          FieldConstants.HEIGHT_DOCK_METERS, PONTOS_DOCA));
    }
  }

  

  public void setIntakeLigado(boolean ligado) {
    intakeLigado = ligado;
  }

  
  public void soltar() {
    Pose2d robo2d = poseRobo.get();
    Pose3d robo = new Pose3d(robo2d);

    for (int i = 0; i < naCaixa.size(); i++) {
      Bloco b = naCaixa.get(i);
      Pose3d p = robo.transformBy(posicaoNaCaixa(i));
      double fundo = p.getZ() - ALTURA_BLOCO / 2;
      Baia baia = baiaEmbaixo(p.getX(), p.getY());

      b.giro = p.getRotation().getZ();
      if (baia != null && fundo >= baia.altura() - 0.02) {
        
        b.x = baia.centroX();
        b.y = baia.centroY();
        b.z = baia.altura() + contarNaBaia(baia) * ALTURA_BLOCO + ALTURA_BLOCO / 2;
        pontuados.add(b);
        pontos += baia.pontos();
      } else {
        
        Translation2d local = paraORobo(robo2d, p.getX(), p.getY());
        if (dentroDoChassi(local.getX(), local.getY())) {
          local = new Translation2d(ROBO_FRENTE + RAIO_BLOCO, local.getY());
        }
        Translation2d chao = paraOCampo(robo2d, local.getX(), local.getY());
        b.x = chao.getX();
        b.y = chao.getY();
        b.z = ALTURA_BLOCO / 2;
        noChao.add(b);
      }
    }
    naCaixa.clear();
  }

  

  public void atualizar() {
    Pose2d robo = poseRobo.get();

    
    for (Bloco b : noChao) b.empurradoPeloRobo = false;
    for (int passada = 0; passada < 3; passada++) {
      empurrarComOChassi(robo);
      separarBlocos();
    }
    if (intakeLigado) {
      coletar(robo);
    }

    
    List<Pose3d> poses = new ArrayList<>();
    for (Bloco b : noChao) poses.add(b.pose());
    for (Bloco b : pontuados) poses.add(b.pose());
    Pose3d robo3d = new Pose3d(robo);
    for (int i = 0; i < naCaixa.size(); i++) poses.add(robo3d.transformBy(posicaoNaCaixa(i)));

    Logger.recordOutput("Simulacao/Blocos", poses.toArray(new Pose3d[0]));
    Logger.recordOutput("Simulacao/Pontos", pontos);
    Logger.recordOutput("Simulacao/BlocosNaCaixa", naCaixa.size());
    Logger.recordOutput("Simulacao/IntakeLigado", intakeLigado);
  }

  
  private void empurrarComOChassi(Pose2d robo) {
    for (Bloco b : noChao) {
      Translation2d local = paraORobo(robo, b.x, b.y);
      double lx = local.getX();
      double ly = local.getY();

      
      double px = MathUtil.clamp(lx, ROBO_TRAS, ROBO_FRENTE);
      double py = MathUtil.clamp(ly, -ROBO_MEIA_LARGURA, ROBO_MEIA_LARGURA);
      double dx = lx - px;
      double dy = ly - py;
      double d = Math.hypot(dx, dy);

      if (d >= RAIO_BLOCO) continue; 

      if (d > 1e-6) {
        
        lx = px + dx / d * RAIO_BLOCO;
        ly = py + dy / d * RAIO_BLOCO;
      } else {
        
        double frente = ROBO_FRENTE - lx;
        double tras = lx - ROBO_TRAS;
        double esquerda = ROBO_MEIA_LARGURA - ly;
        double direita = ly + ROBO_MEIA_LARGURA;
        double menor = Math.min(Math.min(frente, tras), Math.min(esquerda, direita));

        if (menor == frente) lx = ROBO_FRENTE + RAIO_BLOCO;
        else if (menor == tras) lx = ROBO_TRAS - RAIO_BLOCO;
        else if (menor == esquerda) ly = ROBO_MEIA_LARGURA + RAIO_BLOCO;
        else ly = -ROBO_MEIA_LARGURA - RAIO_BLOCO;
      }

      Translation2d campo = paraOCampo(robo, lx, ly);
      b.x = campo.getX();
      b.y = campo.getY();
      b.empurradoPeloRobo = true;
    }
  }

  
  private void coletar(Pose2d robo) {
  if (alturaElevador.getAsDouble() > ELEVADOR_EMBAIXO) return; 

  for (int i = 0; i < noChao.size() && naCaixa.size() < CAPACIDADE; i++) {
    Bloco b = noChao.get(i);
    Translation2d local = paraORobo(robo, b.x, b.y);

    boolean naFrente = local.getX() >= INTAKE_X_MIN && local.getX() <= INTAKE_X_MAX;
    boolean noMeio = Math.abs(local.getY()) <= INTAKE_MEIA_LARGURA;
    if (naFrente && noMeio) {
      noChao.remove(i);
      naCaixa.add(b);
      if (endEffectorSim != null) {
        endEffectorSim.enfileirarDeteccaoDeBloco();
      }
      i--;
    }
  }
}

  
  private void separarBlocos() {
    double minimo = 2 * RAIO_BLOCO;

    for (int i = 0; i < noChao.size(); i++) {
      for (int j = i + 1; j < noChao.size(); j++) {
        Bloco a = noChao.get(i);
        Bloco b = noChao.get(j);
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        double d = Math.hypot(dx, dy);
        if (d >= minimo) continue; 

        
        double nx = d > 1e-6 ? dx / d : 1.0;
        double ny = d > 1e-6 ? dy / d : 0.0;
        double sobreposicao = minimo - d;

        
        double parteA = 0.5;
        if (a.empurradoPeloRobo && !b.empurradoPeloRobo) {
          parteA = 0.0;
          b.empurradoPeloRobo = true;
        } else if (b.empurradoPeloRobo && !a.empurradoPeloRobo) {
          parteA = 1.0;
          a.empurradoPeloRobo = true;
        }
        double parteB = 1.0 - parteA;

        a.x -= nx * sobreposicao * parteA;
        a.y -= ny * sobreposicao * parteA;
        b.x += nx * sobreposicao * parteB;
        b.y += ny * sobreposicao * parteB;
      }
    }

    for (Bloco b : noChao) {
      Translation2d permitido = fisica.empurrarParaFora(b.x, b.y, RAIO_BLOCO);
      b.x = permitido.getX();
      b.y = permitido.getY();
    }
  }

  
  private Transform3d posicaoNaCaixa(int i) {
    double x = CAIXA_X + extensaoBraco.getAsDouble();
    double z = CAIXA_FUNDO_Z + alturaElevador.getAsDouble() - i * ALTURA_BLOCO + ALTURA_BLOCO / 2;
    return new Transform3d(x, CAIXA_Y, z, new Rotation3d()); 
  }

  private static boolean dentroDoChassi(double xLocal, double yLocal) {
    return xLocal > ROBO_TRAS && xLocal < ROBO_FRENTE && Math.abs(yLocal) < ROBO_MEIA_LARGURA;
  }

  private Baia baiaEmbaixo(double x, double y) {
    for (Baia baia : baias) {
      if (baia.contem(x, y)) return baia;
    }
    return null;
  }

  private int contarNaBaia(Baia baia) {
    int n = 0;
    for (Bloco b : pontuados) {
      if (baia.contem(b.x, b.y)) n++;
    }
    return n;
  }

  
  private static Translation2d paraORobo(Pose2d robo, double x, double y) {
    return new Translation2d(x, y).minus(robo.getTranslation()).rotateBy(robo.getRotation().unaryMinus());
  }

  
  private static Translation2d paraOCampo(Pose2d robo, double x, double y) {
    return new Translation2d(x, y).rotateBy(robo.getRotation()).plus(robo.getTranslation());
  }

  
}

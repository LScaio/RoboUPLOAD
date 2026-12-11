package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;

import java.util.ArrayList;
import java.util.List;


public final class CaracterizarFF {
  
  private static final double TAXA_VOLTS_POR_SEGUNDO = 0.3;

  private CaracterizarFF() {}

  public static Command medir(Drive tracao) {
    List<Double> velocidades = new ArrayList<>();
    List<Double> tensoes = new ArrayList<>();
    Timer timer = new Timer();

    return Commands.sequence(
            
            Commands.runOnce(
                () -> {
                  velocidades.clear();
                  tensoes.clear();
                  timer.restart();
                }),

            
            Commands.run(
                    () -> {
                      double volts = timer.get() * TAXA_VOLTS_POR_SEGUNDO;
                      tracao.setVolts(volts, volts);
                      velocidades.add(tracao.velocidadeMedia());
                      tensoes.add(volts);
                    },
                    tracao)

                
                .finallyDo(
                    () -> {
                      tracao.setVolts(0, 0);
                      int n = velocidades.size();
                      double somaX = 0, somaY = 0, somaXY = 0, somaX2 = 0;
                      for (int i = 0; i < n; i++) {
                        double x = velocidades.get(i);
                        double y = tensoes.get(i);
                        somaX += x;
                        somaY += y;
                        somaXY += x * y;
                        somaX2 += x * x;
                      }
                      double divisor = n * somaX2 - somaX * somaX;
                      if (n < 10 || divisor == 0) {
                        System.out.println("CaracterizarFF: poucos dados, rode por mais tempo.");
                        return;
                      }
                      double kS = (somaY * somaX2 - somaX * somaXY) / divisor;
                      double kV = (n * somaXY - somaX * somaY) / divisor;

                      System.out.println("********** Resultado do feedforward **********");
                      System.out.printf("  kS: %.5f V%n", kS);
                      System.out.printf("  kV: %.6f V por unidade de velocidade%n", kV);
                      System.out.println("  amostras: " + n);
                      SmartDashboard.putNumber("FF/kS", kS);
                      SmartDashboard.putNumber("FF/kV", kV);
                    }))
        .withName("CaracterizarFF");
  }
}
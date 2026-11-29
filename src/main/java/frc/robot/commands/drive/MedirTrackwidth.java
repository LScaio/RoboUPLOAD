package frc.robot.commands.drive;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subystems.drive.Drive;

public final class MedirTrackwidth {
  private static final double VOLTS_GIRO = 3.0; 

  private MedirTrackwidth() {}

  public static Command medir(Drive tracao) {
    double[] inicio = new double[3]; 

    return Commands.sequence(
        Commands.runOnce(() -> {
          inicio[0] = tracao.getPositionLeft();
          inicio[1] = tracao.getpositionRight();
          inicio[2] = tracao.getAngulo().getRadians();
        }),
        Commands.run(() -> tracao.setVolts(-VOLTS_GIRO, VOLTS_GIRO), tracao)
    ).finallyDo(() -> {
      tracao.setVolts(0, 0);
      double esquerda = tracao.getPositionLeft() - inicio[0];
      double direita = tracao.getpositionRight()- inicio[1];
      double angulo = tracao.getAngulo().getRadians() - inicio[2];
      if (Math.abs(angulo) < Math.PI) {
        System.out.println("MedirTrackwidth: gire pelo menos 3 voltas.");
        return;
      }
      double trackwidth = (direita - esquerda) / angulo;
      System.out.printf("Voltas: %.2f  Esq: %.3f m  Dir: %.3f m  TRACKWIDTH: %.3f m%n",
          angulo / (2 * Math.PI), esquerda, direita, trackwidth);
      SmartDashboard.putNumber("Trackwidth medido", trackwidth);
    }).withName("MedirTrackwidth");
  }
}
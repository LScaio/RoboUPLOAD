package frc.robot.commands.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subystems.drive.Drive;

public class GirarPara extends Command {
  
  private final Drive tracao;
  private final double AlvoGraus;
  private final double KS = 0.82;
  private final double TOLERANCIA = 0.5;
  private final PIDController pid = new PIDController(0.25,0,0.03);
  
  public GirarPara(Drive tracao, double AlvoGraus) {
    this.tracao = tracao;
    this.AlvoGraus = AlvoGraus;
    pid.enableContinuousInput(-180,180);
    pid.setTolerance(TOLERANCIA);
    addRequirements(tracao);
  }

  @Override
  public void initialize() {
    pid.reset();
  }

  @Override
  public void execute() {
    double atual = tracao.getPose().getRotation().getDegrees();
    double volts = pid.calculate(atual, AlvoGraus);
    double erro = pid.getError();
    if (Math.abs(erro) > TOLERANCIA) {
      volts += KS * Math.signum(erro);
    }
    volts = MathUtil.clamp(volts, -6, 6);
    tracao.setVolts(-volts, volts);
  }

  @Override
  public void end(boolean interrupted) {
    tracao.setVolts(0, 0); 
  }

  @Override
  public boolean isFinished() {
    return pid.atSetpoint() && Math.abs(tracao.getVelocityGyro()) < 5; 
  }
}



package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;

public class GyroIOSim implements GyroIO {

  private final DriveIOSim driveSim;
  private double zeroGraus = 0.0;

  public GyroIOSim(DriveIOSim driveSim) {
    this.driveSim = driveSim;
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.conectado = true;
    inputs.angulo = Rotation2d.fromDegrees(driveSim.getTurnDegress() - zeroGraus);
    inputs.velocityGrausPorSeg = driveSim.getSpeedTurnDegressPorSeg();
  }

  @Override
  public void zerar() {
    zeroGraus = driveSim.getTurnDegress();
  }
}
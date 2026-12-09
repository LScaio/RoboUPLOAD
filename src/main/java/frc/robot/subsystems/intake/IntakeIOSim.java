package frc.robot.subsystems.intake;

import java.util.function.BooleanSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class IntakeIOSim implements IntakeIO {

    private final FlywheelSim m_flywheelSim;
    private double appliedVolts = 0.0;

    private BooleanSupplier sensorSimulado = () -> false;

    public IntakeIOSim(){
    LinearSystem<N1, N1, N1> flywheelPlant =
        LinearSystemId.createFlywheelSystem(DCMotor.getNEO(1), 
        IntakeConstants.MOI_KG_METERS_SQUARED, IntakeConstants.DEFAULT_REDUCTION);

    m_flywheelSim = new FlywheelSim(flywheelPlant, DCMotor.getNEO(1));
}

    public void setSensorBloco(BooleanSupplier sensor) {
        this.sensorSimulado = sensor;
    }

@Override
 public void updateInputs(IntakeIOInputs inputs){
    m_flywheelSim.update(0.02);

    inputs.velocityRpm = m_flywheelSim.getAngularVelocityRPM();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = m_flywheelSim.getCurrentDrawAmps();
    inputs.hasBlock = sensorSimulado.getAsBoolean();
 }

 @Override
  public void setVoltage(double volts){
    appliedVolts = DriverStation.isDisabled() ? 0.0 : MathUtil.clamp(volts, -12.0, 12.0);
    m_flywheelSim.setInputVoltage(appliedVolts);
  }

  @Override
    public void stop(){
        setVoltage(0.0);
    }






}

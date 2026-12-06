package frc.robot.subsystems.endEffector;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class EndEffectorIOSim implements EndEffectorIO {

    private final FlywheelSim m_flywheelSim;
    private double appliedVolts = 0.0;
    private boolean simulatedIntakeSensor = false;
    private double simulatedCanRangeDistanceMeters = 0.50;
    private int canRangePulseCycles = 0;
    private int blocosNaFila = 0;
    private int ciclosRestantesPulso = 0;

    public EndEffectorIOSim(){
        LinearSystem<N1, N1, N1> flywheelPlant =
        LinearSystemId.createFlywheelSystem(DCMotor.getNEO(1),
        EndEffectorConstants.MOI_KG_METERS_SQUARED, EndEffectorConstants.REDUCTION);

        m_flywheelSim = new FlywheelSim(flywheelPlant, DCMotor.getNEO(1));
    }

    @Override
    public void updateInputs(EndEffectorIOInputs inputs){
        m_flywheelSim.update(0.02);

        inputs.velocityRpm = m_flywheelSim.getAngularVelocityRPM();
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = m_flywheelSim.getCurrentDrawAmps();
        inputs.intakeSensor = simulatedIntakeSensor;
        inputs.canRangeDistanceMeters = simulatedCanRangeDistanceMeters;

        if (ciclosRestantesPulso > 0) {
  
        inputs.canRangeDistanceMeters = 0.03;
        ciclosRestantesPulso--;
        } else{
        inputs.canRangeDistanceMeters = simulatedCanRangeDistanceMeters;
        if (blocosNaFila > 0) {
            blocosNaFila--;
            ciclosRestantesPulso = 2; 
        }
        }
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

    public void setSimulatedIntakeSensor(boolean detected) {
    this.simulatedIntakeSensor = detected;
    }

    public void setSimulatedCanRangeDistance(double distanceMeters) {
    this.simulatedCanRangeDistanceMeters = distanceMeters;
    }

    public void simulateBlockEntry() {
    this.canRangePulseCycles = 3;
    }

    public void enfileirarDeteccaoDeBloco() {
    blocosNaFila++;
    }


}
package frc.robot.subsystems.arm;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;

public class ArmIOSim implements ArmIO{

    private final ElevatorSim sim = new ElevatorSim(
    DCMotor.getNEO(1),
    ArmConstants.REDUCTION / ArmConstants.STAGE_MULTIPLIER,
    ArmConstants.ARM_MASS_KG,
    ArmConstants.SPOOL_RADIUS_METERS,
    ArmConstants.MIN_DISTANCE_METERS,
    ArmConstants.MAX_DISTANCE_METERS,
    false,
    ArmConstants.POSITION_OFFSET_METERS);

    private double appliedVolts = 0.0;

    @Override
    public void updateInputs(ArmIOInputs inputs){
        sim.update(0.02);

        inputs.positionMeters = sim.getPositionMeters();
        inputs.velocityMetersPerSec = sim.getVelocityMetersPerSecond();
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = sim.getCurrentDrawAmps();
    }

    @Override
    public void setVoltage(double volts){
        appliedVolts = DriverStation.isDisabled() ? 0.0 : MathUtil.clamp(volts, -12.0, 12.0);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void stop(){
        setVoltage(0.0);
    }







}

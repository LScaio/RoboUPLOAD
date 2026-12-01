package frc.robot.subsystems.elevator;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

public class ElevatorIOSim implements ElevatorIO {

    private final ElevatorSim sim = new ElevatorSim(
    DCMotor.getNEO(2),
    ElevatorConstants.REDUCTION / ElevatorConstants.STAGE_MULTIPLIER,
    ElevatorConstants.ELEVATOR_MASS_KG,
    ElevatorConstants.DRUM_RADIUS_METERS,
    ElevatorConstants.MIN_HEIGHT_METERS,
    ElevatorConstants.MAX_HEIGHT_METERS,
    true,
    ElevatorConstants.POSITION_OFFSET_METERS
    );

    private double appliedVolts = 0.0;

    @Override
    public void updateInputs(ElevatorIOInputs inputs){
        sim.update(0.02);

        inputs.positionMeters = sim.getPositionMeters();
        inputs.velocityMetersPerSec = sim.getVelocityMetersPerSecond();
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = sim.getCurrentDrawAmps();
    }

    @Override
    public void setVoltage(double volts){
        appliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
        appliedVolts = DriverStation.isDisabled() ? 0.0 : MathUtil.clamp(volts, -12.0, 12.0);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void stop(){
        setVoltage(0.0);
    }





}

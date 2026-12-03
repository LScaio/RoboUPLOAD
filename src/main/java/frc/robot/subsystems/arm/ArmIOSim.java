package frc.robot.subsystems.arm;

import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.math.system.plant.DCMotor;

public class ArmIOSim implements ArmIO{

    private final ElevatorSim sim = new ElevatorSim(
    DCMotor.getNEO(1),
    ArmConstants.REDUCTION / ArmConstants.STAGE_MULTIPLIER,
    ArmConstants.ARM_MASS_KG,
    ArmConstants.SPOOL_DIAMETER_METERS,
    ArmConstants.MIN_DISTANCE_METERS,
    ArmConstants.MAX_DISTANCE_METERS,
    false,
    ArmConstants.POSITION_OFFSET_METERS);






}

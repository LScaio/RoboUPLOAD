package frc.robot.subsystems.elevator;
import frc.robot.FieldConstants;

public class ElevatorConstants {

    public static final int ID_MOTOR_LEFT = 11; 
    public static final int ID_MOTOR_RIGHT = 12;
//-------------------------------------------------------------------------------
    public static final double DRIVEN_GEAR_TEETH = 14.0;
    public static final double BELT_PITCH = 0.009525;
    public static final double REDUCTION = 16.0;
    public static final double STAGE_MULTIPLIER = 2.0;
//-------------------------------------------------------------------------------
    public static final double FUNDO_INTAKE_RETO = 0.21;
//-------------------------------------------------------------------------------
    public static final double DRUM_RADIUS_METERS = (DRIVEN_GEAR_TEETH * BELT_PITCH) / (2.0 * Math.PI);
    public static final double METERS_PER_MOTOR_ROTATION = ((DRIVEN_GEAR_TEETH * BELT_PITCH) / REDUCTION) * STAGE_MULTIPLIER;
//-------------------------------------------------------------------------------
    public static final double ELEVATOR_MASS_KG = 22.0;
//-------------------------------------------------------------------------------
    public static final double MIN_HEIGHT_METERS = 0.157;
    public static final double MAX_HEIGHT_METERS = 1.12;
//-------------------------------------------------------------------------------
    public static final double CLEARANCE_METERS = 0.04;
    public static final double TOLERANCE_METERS = 0.015;
//-------------------------------------------------------------------------------
    public static final double POSITION_OFFSET_METERS = 0.157;
//-------------------------------------------------------------------------------
    public static final double HEIGHT_BLOCKS_METERS = FieldConstants.MAX_BLOCK_STACK_METERS;
    public static final double HEIGHT_TABLE_METERS = FieldConstants.HEIGHT_TABLE_METERS;
    public static final double HEIGHT_DOCK_METERS = FieldConstants.HEIGHT_DOCK_METERS;
//-------------------------------------------------------------------------------
    public static final double DOCK_SCORE_POSITION_METERS = HEIGHT_DOCK_METERS + CLEARANCE_METERS + POSITION_OFFSET_METERS - FUNDO_INTAKE_RETO;
    public static final double DOCK_UNLOAD_POSITION_METERS = DOCK_SCORE_POSITION_METERS + 0.08;
    public static final double TABLE_SCORE_POSITION_METERS = HEIGHT_TABLE_METERS + CLEARANCE_METERS + POSITION_OFFSET_METERS - FUNDO_INTAKE_RETO;
    public static final double TABLE_UNLOAD_POSITION_METERS = TABLE_SCORE_POSITION_METERS + 0.08;
//-------------------------------------------------------------------------------
    public static final double P = 10.0;
    public static final double I = 0.0;
    public static final double D = 0.0;
//-------------------------------------------------------------------------------
    public static final double KS = 0.0;
    public static final double KG = 1.32;
    public static final double KV = 7.5;
//-------------------------------------------------------------------------------
    public static final double MAX_VELOCITY_METERS_PER_SEC = 1.3;
    public static final double MAX_ACCELERATION_METERS_PER_SEC_SQ = 3.0;
//-------------------------------------------------------------------------------
    public static final double MINIMUM_ARM_HEIGHT = 0.30;




}

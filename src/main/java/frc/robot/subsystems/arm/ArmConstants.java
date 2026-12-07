package frc.robot.subsystems.arm;

import edu.wpi.first.math.trajectory.TrapezoidProfile;

public class ArmConstants {

    public static final int ID_MOTOR = 23;
//-------------------------------------------------------------------------------
    public static final double REDUCTION = 9.0;
    public static final double STAGE_MULTIPLIER = 2.0;
    public static final double SPOOL_DIAMETER_METERS = 0.0172; 
//-------------------------------------------------------------------------------
    public static final double ARM_MASS_KG = 6.09;
//-------------------------------------------------------------------------------
    public static final double MIN_DISTANCE_METERS = 0.0;
    public static final double MAX_DISTANCE_METERS = 0.60;
    public static final double POSITION_OFFSET_METERS = 0.0;
    public static final double SCORING_METERS = 0.60;
    // CAD: quando o caixote anda 0,565 m, o estagio do meio anda 0,24 m
    public static final double MIDDLE_STAGE_FRACTION = 0.24 / 0.565;
//-------------------------------------------------------------------------------
    public static final double TOLERANCE_METERS = 0.015;
//-------------------------------------------------------------------------------
    public static final double METERS_PER_MOTOR_ROTATION = (Math.PI * SPOOL_DIAMETER_METERS * STAGE_MULTIPLIER) / REDUCTION;
    public static final double SPOOL_RADIUS_METERS = SPOOL_DIAMETER_METERS / 2;
//-------------------------------------------------------------------------------
    public static final double P = 25.0;
    public static final double I = 0.0;
    public static final double D = 0.0;
//-------------------------------------------------------------------------------
    public static final double MAX_VELOCITY_METERS_PER_SEC = 1.3;
    public static final double MAX_ACCELERATION_METERS_PER_SEC_SQ = 3.5;
//------------------------------------------------------------------------------

    public static final TrapezoidProfile.Constraints STRETCH_PROFILE = new TrapezoidProfile.Constraints(MAX_VELOCITY_METERS_PER_SEC, MAX_ACCELERATION_METERS_PER_SEC_SQ);
    public static final TrapezoidProfile.Constraints RETRACT_PROFILE = new TrapezoidProfile.Constraints(MAX_VELOCITY_METERS_PER_SEC, MAX_ACCELERATION_METERS_PER_SEC_SQ);
    public static final double RETRACT_SAFE_METERS = 0.20;

}

package frc.robot.subsystems.arm;

public class ArmConstants {

    public static final int ID_MOTOR = 22;
//-------------------------------------------------------------------------------
    public static final double REDUCTION = 24.0;
    public static final double STAGE_MULTIPLIER = 2.0;
    public static final double SPOOL_DIAMETER_METERS = 0.0; //Alterar antes de testar, perguntar sobre para a mecanica
//-------------------------------------------------------------------------------
    public static final double ARM_MASS_KG = 6.09;
//-------------------------------------------------------------------------------
    public static final double MIN_DISTANCE_METERS = 0.0;
    public static final double MAX_DISTANCE_METERS = 0.60;
//-------------------------------------------------------------------------------
    public static final double METERS_PER_MOTOR_ROTATION = (Math.PI * SPOOL_DIAMETER_METERS * STAGE_MULTIPLIER) / REDUCTION;
//-------------------------------------------------------------------------------
    public static final double P = 10.0;
    public static final double I = 0.0;
    public static final double D = 0.0;


}

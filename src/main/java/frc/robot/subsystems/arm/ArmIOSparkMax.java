package frc.robot.subsystems.arm;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import frc.robot.subsystems.elevator.ElevatorConstants;

public class ArmIOSparkMax implements ArmIO{

    private final SparkMax motor = new SparkMax(ArmConstants.ID_MOTOR, MotorType.kBrushless);
    private final RelativeEncoder encoderMotor = motor.getEncoder();

    public ArmIOSparkMax(){

        SparkMaxConfig motorConfig = new SparkMaxConfig();

        motorConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(40);
        motorConfig.encoder.positionConversionFactor(ElevatorConstants.METERS_PER_MOTOR_ROTATION)
        .velocityConversionFactor(ElevatorConstants.METERS_PER_MOTOR_ROTATION / 60.0);

        motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(ArmIOInputs inputs){
        inputs.positionMeters = encoderMotor.getPosition();
        inputs.velocityMetersPerSec = encoderMotor.getVelocity();
        inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
        inputs.currentAmps = motor.getOutputCurrent();
    }


    @Override
    public void setVoltage(double volts){
        motor.setVoltage(volts);
    }

    @Override
    public void stop(){
        motor.stopMotor();
    }

}

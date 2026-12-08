package frc.robot.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

public class IntakeIOSparkMax implements IntakeIO {

    private final SparkMax motor = new SparkMax(IntakeConstants.ID_MOTOR, MotorType.kBrushless);

    private final RelativeEncoder encoder = motor.getEncoder();

    public IntakeIOSparkMax(){
        SparkMaxConfig motorConfig = new SparkMaxConfig();

        motorConfig.idleMode(IdleMode.kCoast).smartCurrentLimit(40).inverted(true);
        motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs){
        inputs.velocityRpm =  encoder.getVelocity();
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

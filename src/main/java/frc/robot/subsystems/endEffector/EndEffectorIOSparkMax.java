package frc.robot.subsystems.endEffector;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DigitalInput;
import com.ctre.phoenix6.hardware.CANrange;

public class EndEffectorIOSparkMax implements EndEffectorIO{

    private final SparkMax motor = new SparkMax(EndEffectorConstants.ID_MOTOR, MotorType.kBrushless);
    private final DigitalInput quickIr = new DigitalInput(EndEffectorConstants.DIO_DOOR_QUICK_IR);
    private final CANrange canRange = new CANrange(EndEffectorConstants.CAN_RANGE_ID, "rio");

    private final RelativeEncoder encoder = motor.getEncoder();

    public EndEffectorIOSparkMax(){
         SparkMaxConfig motorConfig = new SparkMaxConfig();

        motorConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(40);
        motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(EndEffectorIOInputs inputs){
        inputs.velocityRpm =  encoder.getVelocity();
        inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
        inputs.currentAmps = motor.getOutputCurrent();
        inputs.intakeSensor = !quickIr.get();
        inputs.canRangeDistanceMeters = canRange.getDistance().getValueAsDouble();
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

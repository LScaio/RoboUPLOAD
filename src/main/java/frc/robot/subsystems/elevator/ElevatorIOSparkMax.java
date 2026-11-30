package frc.robot.subsystems.elevator;


import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

public class ElevatorIOSparkMax implements ElevatorIO {

    private final SparkMax leftMotor = new SparkMax(ElevatorConstants.ID_MOTOR_LEFT, MotorType.kBrushless);
    private final SparkMax rightMotor = new SparkMax(ElevatorConstants.ID_MOTOR_RIGHT, MotorType.kBrushless);

    private final RelativeEncoder encoderLeft = leftMotor.getEncoder();
    
    
    public ElevatorIOSparkMax(){
        SparkMaxConfig leftConfig = new SparkMaxConfig();
        SparkMaxConfig rightConfig = new SparkMaxConfig();

        leftConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(40);
        rightConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(40).follow(leftMotor, true);//conferir se estão espelhados ou não antes de testar no robo real    
        
        leftConfig.encoder.positionConversionFactor(ElevatorConstants.METERS_PER_MOTOR_ROTATION)
        .velocityConversionFactor(ElevatorConstants.METERS_PER_MOTOR_ROTATION / 60.0);
        

        leftMotor.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        rightMotor.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        encoderLeft.setPosition(ElevatorConstants.POSITION_OFFSET_METERS);
        
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs){
        inputs.positionMeters = encoderLeft.getPosition();
        inputs.velocityMetersPerSec = encoderLeft.getVelocity();
        inputs.appliedVolts = leftMotor.getAppliedOutput() * leftMotor.getBusVoltage();
        inputs.currentAmps = leftMotor.getOutputCurrent();
    }

    @Override
    public void setVoltage(double volts){
        leftMotor.setVoltage(volts);
    }

    @Override
    public void stop(){
        leftMotor.stopMotor();
    }

}

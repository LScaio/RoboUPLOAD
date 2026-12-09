package frc.robot.subsystems.intake;
import org.littletonrobotics.junction.AutoLog;



public interface IntakeIO {

    @AutoLog
    public static class IntakeIOInputs{
        public double velocityRpm = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
        public boolean hasBlock = false;
    }

    default void updateInputs(IntakeIOInputs inputs) {}

    default void setVoltage(double volts) {}

    default void stop() {}
    
}   

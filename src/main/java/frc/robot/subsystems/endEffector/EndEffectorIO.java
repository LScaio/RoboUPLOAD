package frc.robot.subsystems.endEffector;

import org.littletonrobotics.junction.AutoLog;

public interface EndEffectorIO {
    
    @AutoLog
    public static class EndEffectorIOInputs {
        public double velocityRpm = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
        
        public boolean intakeSensor = false;
        public double canRangeDistanceMeters = 0.0;
    }

    public default void updateInputs(EndEffectorIOInputs inputs) {}

    public default void setVoltage(double volts) {}

    public default void stop() {}
}

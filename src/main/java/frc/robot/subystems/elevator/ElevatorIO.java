package frc.robot.subystems.elevator;

public interface ElevatorIO {

   public static class ElevatorIOInputs{
        public double positionMeters;
        public double velocityMetersPerSec;
        public double appliedVolts;
        public double currentAmps;
    }

    default void updateInputs(ElevatorIOInputs inputs){}

    default void setVoltage(double volts){}

    default void stop(){}
}

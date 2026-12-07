package frc.robot.subsystems.arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase{
    
    private final ArmIO io;
    private boolean forwardAndBackward = false;
    private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
    private double goalDistanceMeters = ArmConstants.POSITION_OFFSET_METERS;
    private final ProfiledPIDController pid = new ProfiledPIDController(ArmConstants.P, ArmConstants.I, ArmConstants.D, 
    new TrapezoidProfile.Constraints(ArmConstants.MAX_VELOCITY_METERS_PER_SEC, ArmConstants.MAX_ACCELERATION_METERS_PER_SEC_SQ));

    public Arm(ArmIO io){
        this.io = io;
        pid.setTolerance(ArmConstants.TOLERANCE_METERS);
    }

    public void setGoalDistance(double newHeightMeters){
        goalDistanceMeters = MathUtil.clamp(newHeightMeters, ArmConstants.MIN_DISTANCE_METERS, ArmConstants.MAX_DISTANCE_METERS);
    }

     @Override
    public void periodic(){

        io.updateInputs(inputs);
        
        Logger.processInputs("Arm", inputs);

        if (DriverStation.isDisabled()) {
        goalDistanceMeters = inputs.positionMeters;  
        pid.reset(inputs.positionMeters);
    }

        if(forwardAndBackward == true){
        setGoalDistance(ArmConstants.SCORING_METERS);
    } else{
        setGoalDistance(ArmConstants.POSITION_OFFSET_METERS);
    }


        double pidOutput = pid.calculate(inputs.positionMeters, goalDistanceMeters);
        if(Math.abs(inputs.positionMeters - ArmConstants.POSITION_OFFSET_METERS) <= ArmConstants.TOLERANCE_METERS
        && Math.abs(goalDistanceMeters - ArmConstants.POSITION_OFFSET_METERS) <= ArmConstants.TOLERANCE_METERS){
            io.setVoltage(0);
        }else{
            io.setVoltage(pidOutput);
        }

        Logger.recordOutput("Arm/GoalMeters", goalDistanceMeters);
        Logger.recordOutput("Arm/SetpointPositionMeters", pid.getSetpoint().position);
        Logger.recordOutput("Arm/SetpointVelocityMetersPerSec", pid.getSetpoint().velocity);
        Logger.recordOutput("Arm/AtGoal", atGoal());
        Logger.recordOutput("Arm/PidOutputVolts", pidOutput);


        
        
        if (DriverStation.isDisabled()) {
        forwardAndBackward = false;  
    }

    }

    public void setMode(Boolean mode){
        pid.setConstraints(mode ? ArmConstants.RETRACT_PROFILE : ArmConstants.RETRACT_PROFILE);
        this.forwardAndBackward = mode;
    }

    public boolean atOnAndOff(){
        return
        forwardAndBackward;
    }
    
    public void setAlterMode(){
        forwardAndBackward = !forwardAndBackward;
    }

    public Command setModeCommand(Boolean mode){
        return
        runOnce(() -> setMode(mode));
    }

    public Command setAlterModeCommand(){
        return
        runOnce(() -> setAlterMode());
    }

    public double getScoringMode(){
        return
        ArmConstants.SCORING_METERS;
    }

    public boolean atGoal(){
    return
    pid.atGoal();
    }
    
    public double getPositionMeters(){
    return
    inputs.positionMeters;
    }

    public Command goToDistanceCommand(double distanceMeters){
        return
        runOnce(() -> setGoalDistance(distanceMeters)).andThen(Commands.waitUntil(this::atGoal)); 
    }


}

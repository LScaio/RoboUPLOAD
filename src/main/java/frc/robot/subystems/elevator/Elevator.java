package frc.robot.subystems.elevator;


import java.util.Set;

import javax.print.attribute.standard.RequestingUserName;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subystems.elevator.Elevator.ScoringMode;
import frc.robot.subystems.elevator.ElevatorIO.ElevatorIOInputs;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

public class Elevator extends SubsystemBase{
    private final ElevatorIO io;
    private final ElevatorIOInputs inputs = new ElevatorIOInputs();
    private double goalHeightMeters = ElevatorConstants.POSITION_OFFSET_METERS;
    private final ProfiledPIDController pid = new ProfiledPIDController(ElevatorConstants.P, ElevatorConstants.I, ElevatorConstants.D, 
    new TrapezoidProfile.Constraints(ElevatorConstants.MAX_VELOCITY_METERS_PER_SEC, ElevatorConstants.MAX_ACCELERATION_METERS_PER_SEC_SQ));
    private final ElevatorFeedforward ff = new ElevatorFeedforward(ElevatorConstants.KS, ElevatorConstants.KG, ElevatorConstants.KV);

    public enum ScoringMode { DOCK, TABLE }
    private ScoringMode currentMode = ScoringMode.TABLE;

    public Elevator(ElevatorIO io){
        this.io = io;
        pid.setTolerance(ElevatorConstants.TOLERANCE_METERS);
    }

    public void setGoalHeight(double newHeightMeters){
        goalHeightMeters = MathUtil.clamp(newHeightMeters, ElevatorConstants.MIN_HEIGHT_METERS, ElevatorConstants.MAX_HEIGHT_METERS);
    }

    @Override
    public void periodic(){
        io.updateInputs(inputs);
        double pidOutput = pid.calculate(inputs.positionMeters, goalHeightMeters);
        double ffOutput = ff.calculate(pid.getSetpoint().velocity);
        io.setVoltage(pidOutput + ffOutput);
    }

    public void setScoringMode(ScoringMode mode){
        this.currentMode = mode;
    }

    public ScoringMode getScoringMode(){
        return
        currentMode;
    }

    public boolean atGoal(){
        return
        pid.atGoal();
    }

    public double getPositionMeters(){
        return
        inputs.positionMeters;
    }

    public Command setScoringModeCommand(ScoringMode mode){
        return
        runOnce(() -> setScoringMode(mode));
    }

    public Command goToHeightCommand(double heightMeters){
        return
        runOnce(() -> setGoalHeight(heightMeters)).andThen(Commands.waitUntil(this::atGoal)); 
    }

    public Command goToScorePositionCommand(){
        return Commands.defer(() -> {
            if (currentMode == ScoringMode.TABLE){
                return goToHeightCommand(ElevatorConstants.TABLE_SCORE_POSITION_METERS);
            } else{
                return goToHeightCommand(ElevatorConstants.DOCK_SCORE_POSITION_METERS);
            }
        }, Set.of(this));
    }

    public Command goToUnloadPositionCommand(){
        return Commands.defer(()-> {
            if (currentMode == ScoringMode.TABLE){
                return goToHeightCommand(ElevatorConstants.TABLE_UNLOAD_POSITION_METERS);
            } else{
                return goToHeightCommand(ElevatorConstants.DOCK_UNLOAD_POSITION_METERS);
            } 
        },Set.of(this));
    }

    public Command stowCommand(){
        return  goToHeightCommand(ElevatorConstants.POSITION_OFFSET_METERS);
    }




}

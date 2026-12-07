package frc.robot.subsystems.elevator;


import java.util.Set;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;

public class Elevator extends SubsystemBase{
    private final ElevatorIO io;
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
    private double goalHeightMeters = ElevatorConstants.POSITION_OFFSET_METERS;
    private final ProfiledPIDController pid = new ProfiledPIDController(ElevatorConstants.P, ElevatorConstants.I, ElevatorConstants.D, 
    new TrapezoidProfile.Constraints(ElevatorConstants.MAX_VELOCITY_METERS_PER_SEC, ElevatorConstants.MAX_ACCELERATION_METERS_PER_SEC_SQ));
    private final ElevatorFeedforward ff = new ElevatorFeedforward(ElevatorConstants.KS, ElevatorConstants.KG, ElevatorConstants.KV);

    private DoubleSupplier minimumHeight = () ->ElevatorConstants.MIN_HEIGHT_METERS;

    public void  setMinimumHeight(DoubleSupplier minimumHeight) {
        this.minimumHeight = minimumHeight;
    }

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
        
        Logger.processInputs("Elevator", inputs);

        
        if (DriverStation.isDisabled()) {
        goalHeightMeters = inputs.positionMeters;  
        pid.reset(inputs.positionMeters);
    }   
        double safeTarget = Math.max(goalHeightMeters,minimumHeight.getAsDouble());
        double pidOutput = pid.calculate(inputs.positionMeters, safeTarget);
        double ffOutput = ff.calculate(pid.getSetpoint().velocity);
        if (Math.abs(inputs.positionMeters - ElevatorConstants.POSITION_OFFSET_METERS) <= ElevatorConstants.TOLERANCE_METERS 
        && Math.abs(safeTarget - ElevatorConstants.POSITION_OFFSET_METERS) <= ElevatorConstants.TOLERANCE_METERS){
            io.setVoltage(0);
        }else {
            io.setVoltage(pidOutput + ffOutput);
        } 

        
        Logger.recordOutput("Elevator/GoalMeters", goalHeightMeters);
        Logger.recordOutput("Elevator/SetpointPositionMeters", pid.getSetpoint().position);
        Logger.recordOutput("Elevator/SetpointVelocityMetersPerSec", pid.getSetpoint().velocity);
        Logger.recordOutput("Elevator/AtGoal", atGoal());
        Logger.recordOutput("Elevator/PidOutputVolts", pidOutput);
        Logger.recordOutput("Elevator/FeedforwardVolts", ffOutput);
        Logger.recordOutput("Elevator/ScoringMode", currentMode.toString());


        // As poses do modelo 3D (Robo/Componentes) agora sao publicadas no RobotContainer,
        // porque dependem do elevador e do braco ao mesmo tempo.
    }

    public void setScoringMode(ScoringMode mode){
        this.currentMode = mode;
    }

    public ScoringMode getScoringMode(){
        return
        currentMode;
    }

    public boolean atGoal(){
        return pid.atGoal() && Math.abs(goalHeightMeters - Math.max(goalHeightMeters, minimumHeight.getAsDouble())) < 1e-6;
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

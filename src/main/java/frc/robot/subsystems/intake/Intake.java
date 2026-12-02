package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class Intake extends SubsystemBase{
    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
    private boolean onAndOff = false;

    public Intake(IntakeIO io){
        this.io = io;
    }

    @Override
    public void periodic(){
            
        io.updateInputs(inputs);
        
        Logger.processInputs("Intake", inputs);

        
        if (DriverStation.isDisabled()) {
        onAndOff = false;    
    }

    if(onAndOff == true){
        io.setVoltage(IntakeConstants.GOAL_VOLTS);
    } else{
        io.setVoltage(0);
    }

    Logger.recordOutput("Intake/On?", onAndOff);
   }

    public void setMode(Boolean mode){
        this.onAndOff = mode;
    }

    
    
    public boolean atOnAndOff(){
        return
        onAndOff;
    }
    
    public void setAlterMode(){
        onAndOff = !onAndOff;
    }

    public Command setModeCommand(Boolean mode){
        return
        runOnce(() -> setMode(mode));
    }

    public Command setAlterModeCommand(){
        return
        runOnce(() -> setAlterMode());
    }
}

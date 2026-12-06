package frc.robot.subsystems.endEffector;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class EndEffector extends SubsystemBase{

    private final EndEffectorIO io;
    private final EndEffectorIOInputsAutoLogged inputs = new EndEffectorIOInputsAutoLogged();
    private double targetVolts = 0.0;
    private int pieceCount = 0;
    private boolean previousCanRangeTriggered = false;
    


    public EndEffector(EndEffectorIO io){
        this.io = io;
    }

    @Override
    public void periodic(){
        io.updateInputs(inputs);
        
        Logger.processInputs("EndEffector", inputs);
        if (DriverStation.isDisabled()) {
        targetVolts = 0.0;
        }

        boolean currentCanRangeTriggered = hasBlockAtCanRange();

        if (currentCanRangeTriggered && !previousCanRangeTriggered && pieceCount < 3) {
        pieceCount++;
        }
        previousCanRangeTriggered = currentCanRangeTriggered;

        
        if (targetVolts >= 0.0) {
        if (!isFull() && currentCanRangeTriggered) {
        targetVolts = EndEffectorConstants.GOAL_VOLTS;
        } else {
        targetVolts = 0.0;
        }
        }
        

        io.setVoltage(targetVolts);

        Logger.recordOutput("EndEffector/PieceCount", pieceCount);
        Logger.recordOutput("EndEffector/IsFull", isFull());
    }

    public Command downloadCommand() {
    return startEnd(
        () -> targetVolts = -EndEffectorConstants.GOAL_VOLTS,
        () -> {
            targetVolts = 0.0;
            resetPieceCount();
        });
    }

    public Command ejectIntrusiveBlockCommand() {
    return Commands.sequence(
      Commands.waitSeconds(0.10),
      runOnce(() -> targetVolts = -EndEffectorConstants.GOAL_VOLTS),
      Commands.waitUntil(() -> !hasBlockAtCorridor()),
      runOnce(() -> targetVolts = 0.0));
    }

    public boolean hasBlockAtCanRange() {
    return inputs.canRangeDistanceMeters > 0.01
    && inputs.canRangeDistanceMeters < EndEffectorConstants.BLOCK_DETECTED_THRESHOLD_METER_INBOX;
    }

    public boolean hasBlockAtCorridor() {
    return inputs.intakeSensor;
    }

    public int getPieceCount() {
    return pieceCount;
    }

    public boolean isFull() {
    return pieceCount >= 3;
    }

    public void resetPieceCount() {
    pieceCount = 0;
    }

    public Command runVoltsCommand(double volts) {
    return startEnd(() -> targetVolts = volts, () -> targetVolts = 0.0);
    }
    
}
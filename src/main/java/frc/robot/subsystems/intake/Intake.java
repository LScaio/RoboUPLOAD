package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake extends SubsystemBase {
    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
    private double targetVolts = 0.0;

    public Intake(IntakeIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        if (DriverStation.isDisabled()) {
            targetVolts = 0.0;
        }

        io.setVoltage(targetVolts);

        Logger.recordOutput("Intake/TargetVolts", targetVolts);
        Logger.recordOutput("Intake/On?", targetVolts != 0.0);
    }

    public void setVoltage(double volts) {
        this.targetVolts = volts;
    }

    public void stop() {
        this.targetVolts = 0.0;
    }

    public boolean atOnAndOff() {
    return targetVolts > 0.0;
    }

    
    public Command runIntakeCommand() {
        return startEnd(
            () -> setVoltage(IntakeConstants.GOAL_VOLTS),
            this::stop);
    }

    
    public Command reverseCommand() {
        return startEnd(
            () -> setVoltage(-IntakeConstants.GOAL_VOLTS),
            this::stop);
    }

    public boolean hasBlock() {
        return inputs.hasBlock;
    }

    public boolean estaSoltando() {
        return targetVolts < 0.0;
    }

    public Command pegarCommand() {
        return runIntakeCommand().until(this::hasBlock).withName("Intake.Pegar");
    }

    public Command soltaCommand() {
        return reverseCommand().withTimeout(IntakeConstants.TEMPO_SOLTAR).withName("Intake.Soltar");
    }
}
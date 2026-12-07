package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.Elevator.ScoringMode;
import frc.robot.subsystems.endEffector.EndEffector;

public class Superstructure {

    public static Command raise(Elevator elevator,Arm arm,ScoringMode mode){
        return Commands.sequence(
            Commands.runOnce(() -> elevator.setScoringMode(mode)),
            Commands.parallel(elevator.goToScorePositionCommand(), arm.setModeCommand(true)));
    }

    public static Command drop(Elevator elevator,Arm arm,EndEffector endEffector, Runnable dropSim) {
        return Commands.sequence(
            Commands.waitUntil(elevator::atGoal).withTimeout(2),
            arm.setModeCommand(true),
            Commands.waitUntil(() -> Math.abs(arm.getPositionMeters() - ArmConstants.SCORING_METERS) < ArmConstants.TOLERANCE_METERS).withTimeout(3),
            Commands.parallel(endEffector.downloadCommand().withTimeout(0.4),elevator.goToUnloadPositionCommand().withTimeout(1.5),Commands.runOnce(dropSim)));
    }

    public static Command retract(Elevator elevator, Arm arm) {
        return Commands.parallel(arm.setModeCommand(false), elevator.stowCommand().withTimeout(4));
    }
}

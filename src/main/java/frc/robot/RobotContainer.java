package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.drive.AndarReto;
import frc.robot.commands.drive.CaracterizarFF;
import frc.robot.commands.drive.GirarAte;
import frc.robot.subystems.drive.Drive;
import frc.robot.subystems.drive.DriveIOSparkMax;
import frc.robot.subystems.drive.GyroIOPigeon2;
import frc.robot.subystems.drive.DriveIOSim;
import frc.robot.subystems.drive.GyroIOSim;
import frc.robot.subystems.elevator.Elevator;
import frc.robot.subystems.elevator.ElevatorIOSparkMax;
import frc.robot.subystems.elevator.ElevatorIOSim;
import frc.robot.subystems.elevator.Elevator.ScoringMode;
import frc.robot.simulation.FieldConstants;

public class RobotContainer {
  
  Drive tracao;
  Elevator elevator;

  CommandXboxController controle = new CommandXboxController(0);

  public RobotContainer() {
    if (RobotBase.isReal()) {
      tracao = new Drive(new DriveIOSparkMax(), new GyroIOPigeon2());
    }  else {
      DriveIOSim driveSim = new DriveIOSim();
      tracao = new Drive(driveSim, new GyroIOSim(driveSim));
    }
    configureBindings();
//-------------------------------------------------------------------------------
        if (RobotBase.isReal()) {
      tracao = new Drive(new DriveIOSparkMax(), new GyroIOPigeon2());
      elevator = new Elevator(new ElevatorIOSparkMax());
    } else {
      DriveIOSim driveSim = new DriveIOSim();
      tracao = new Drive(driveSim, new GyroIOSim(driveSim));
      elevator = new Elevator(new ElevatorIOSim());
    }
      }

  private void configureBindings() {
    tracao.setDefaultCommand(tracao.run(() -> {
          double speed = MathUtil.applyDeadband(-controle.getLeftY() * 0.8, 0.1);
          double rotacao = MathUtil.applyDeadband(-controle.getRightX() * 0.6, 0.1);
          tracao.arcade(speed, rotacao);
        }));
    controle.a().toggleOnTrue(tracao.commandTurbo());
    controle.povUp().whileTrue(CaracterizarFF.medir(tracao));
//-------------------------------------------------------------------------------
        controle.povLeft().onTrue(elevator.setScoringModeCommand(ScoringMode.TABLE));
        controle.povRight().onTrue(elevator.setScoringModeCommand(ScoringMode.DOCK));

        controle.y().onTrue(elevator.goToScorePositionCommand());
        controle.x().onTrue(elevator.goToUnloadPositionCommand());
        controle.b().onTrue(elevator.stowCommand());

  }

  public Command getAutonomousCommand() {
    return Commands.sequence(
        Commands.runOnce(() -> tracao.resetarPose(FieldConstants.ROBOT_START_POSE)),
        new GirarAte(tracao, 90).withTimeout(5),
        new AndarReto(tracao, 1)
    );
}
}

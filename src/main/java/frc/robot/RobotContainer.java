package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.drive.AndarReto;
import frc.robot.subsystems.drive.CaracterizarFF;
import frc.robot.subsystems.drive.GirarAte;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIOSparkMax;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIOSparkMax;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.elevator.Elevator.ScoringMode;
import frc.robot.FieldConstants;

public class RobotContainer {
  
  Drive tracao;
  Elevator elevator;

  CommandXboxController controle = new CommandXboxController(0);

  public RobotContainer() {
    if (RobotBase.isReal()) {
      tracao = new Drive(new DriveIOSparkMax(), new GyroIOPigeon2());
      elevator = new Elevator(new ElevatorIOSparkMax());
    }  else {
      DriveIOSim driveSim = new DriveIOSim();
      tracao = new Drive(driveSim, new GyroIOSim(driveSim));
      elevator = new Elevator(new ElevatorIOSim());
    }
      configureBindings();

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
//-------------------------------------------------------------------------------
  }

  public Command getAutonomousCommand() {
    return Commands.sequence(
        Commands.runOnce(() -> tracao.resetarPose(FieldConstants.ROBOT_START_POSE)),
        new GirarAte(tracao, 90).withTimeout(5),
        new AndarReto(tracao, 1)
    );
}
}

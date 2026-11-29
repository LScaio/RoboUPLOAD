package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.drive.CaracterizarFF;
import frc.robot.commands.drive.GirarAte;
import frc.robot.commands.drive.MedirTrackwidth;
import frc.robot.subystems.drive.Drive;
import frc.robot.subystems.drive.DriveIOSparkMax;
import frc.robot.subystems.drive.GyroIOPigeon2;
import frc.robot.subystems.drive.DriveIOSim;
import frc.robot.subystems.drive.GyroIOSim;

public class RobotContainer {
  
  Drive tracao;
  CommandXboxController controle = new CommandXboxController(0);

  private final SendableChooser<Command> autos;

  public RobotContainer() {
    if (RobotBase.isReal()) {
      tracao = new Drive(new DriveIOSparkMax(), new GyroIOPigeon2());
    }  else {
      DriveIOSim driveSim = new DriveIOSim();
      tracao = new Drive(driveSim, new GyroIOSim(driveSim));
    }
    NamedCommands.registerCommand("Girar90", new GirarAte(tracao, 90));
    NamedCommands.registerCommand("Esperar1s", Commands.waitSeconds(1));

    autos = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("autos", autos);

    configureBindings();
  }

  private void configureBindings() {
    tracao.setDefaultCommand(tracao.run(() -> {
          double speed = MathUtil.applyDeadband(-controle.getLeftY() * 0.8, 0.1);
          double rotacao = MathUtil.applyDeadband(-controle.getRightX() * 0.8, 0.1);
          tracao.arcade(speed, rotacao);
        }));
    controle.a().toggleOnTrue(tracao.commandTurbo());
    
    
    controle.povUp().whileTrue(CaracterizarFF.medir(tracao));
    controle.povDown().whileTrue(MedirTrackwidth.medir(tracao));
  }

  public Command getAutonomousCommand() {
    return autos.getSelected();
  }
}

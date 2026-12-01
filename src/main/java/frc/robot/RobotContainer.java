package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.drive.Alinhar;
import frc.robot.commands.drive.CaracterizarFF;
import frc.robot.commands.drive.GirarPara;
import frc.robot.commands.drive.MedirTrackwidth;
import frc.robot.subystems.drive.Drive;
import frc.robot.subystems.drive.DriveIOSparkMax;
import frc.robot.subystems.drive.GyroIOPigeon2;
import frc.robot.subystems.drive.DriveIOSim;
import frc.robot.subystems.drive.GyroIOSim;
import frc.robot.subystems.vision.Vision;
import frc.robot.subystems.vision.VisionConstats;
import frc.robot.subystems.vision.VisionIO;
import frc.robot.subystems.vision.VisionIOLimelight;

public class RobotContainer {
  
  Drive tracao;
  Vision vision;  
  CommandXboxController controle = new CommandXboxController(0);

  private final SendableChooser<Command> autos;

  public RobotContainer() {
    if (RobotBase.isReal()) {
      tracao = new Drive(new DriveIOSparkMax(), new GyroIOPigeon2());
      vision = new Vision(tracao::addVisionMeasurement, new VisionIOLimelight(VisionConstats.NOME_LIMELIGHT, () -> tracao.getPose().getRotation()));
    }  else {
      DriveIOSim driveSim = new DriveIOSim();
      tracao = new Drive(driveSim, new GyroIOSim(driveSim));
      vision = new Vision(tracao::addVisionMeasurement, new VisionIO() {});
    }

    vision = new Vision(tracao::addVisionMeasurement, new VisionIO() {});

    NamedCommands.registerCommand("Esperar1s", Commands.waitSeconds(1));
    NamedCommands.registerCommand("GirarPara90", new GirarPara(tracao, 90).withTimeout(1.5));
    NamedCommands.registerCommand("GirarPara0", new GirarPara(tracao, 0).withTimeout(1.5));
    NamedCommands.registerCommand("GirarPara180", new GirarPara(tracao, 180).withTimeout(1.5));
    NamedCommands.registerCommand("GirarPara-90", new GirarPara(tracao, -90).withTimeout(1.5));
    NamedCommands.registerCommand("AlinharID1", Alinhar.comTag(tracao, 1, 0.80));

    autos = AutoBuilder.buildAutoChooser("Oficial1");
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
    controle.b().whileTrue(Alinhar.comTag(tracao, 1, 0.80));
    
    
    controle.povUp().whileTrue(CaracterizarFF.medir(tracao));
    controle.povDown().whileTrue(MedirTrackwidth.medir(tracao));
  }

  private Command lastAuto = null;

  public void positionAtTheBeginningOfTheAuto() {
    Command auto = autos.getSelected();
    if (auto != lastAuto && auto instanceof PathPlannerAuto autoPP) {
      tracao.resetPose(autoPP.getStartingPose());
    }
    lastAuto = auto;
  }

  public Command getAutonomousCommand() {
    return autos.getSelected();
  }
}

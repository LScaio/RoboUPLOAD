package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import frc.robot.commands.Alinhar;
import frc.robot.commands.GirarPara;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmConstants;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.arm.ArmIOSparkMax;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIOSparkMax;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstats;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIOSparkMax;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOSparkMax;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.elevator.Elevator.ScoringMode;
import frc.robot.simulation.ArenaSimulada;
import frc.robot.simulation.FieldConstants;
import frc.robot.subsystems.elevator.ElevatorConstants;

import org.littletonrobotics.junction.Logger;

// import frc.robot.commands.MedirTrackwidth;
// import frc.robot.commands.CaracterizarFF;
// import frc.robot.commands.GirarPara;

public class RobotContainer {
  
  Drive tracao;
  Vision vision;  
  Elevator elevator;
  Intake intake;
  Arm arm;

  private ArenaSimulada arenaSimulada = null;

  CommandXboxController controle = new CommandXboxController(Constants.CONTROLE_PILOTO);

  private final SendableChooser<Command> autos;

  public RobotContainer() {
    if (RobotBase.isReal()) {
      tracao = new Drive(new DriveIOSparkMax(), new GyroIOPigeon2());
      elevator = new Elevator(new ElevatorIOSparkMax());
      intake = new Intake(new IntakeIOSparkMax());
      vision = new Vision(tracao::addVisionMeasurement, new VisionIOLimelight(VisionConstats.NOME_LIMELIGHT, () -> tracao.getPose().getRotation()));
      arm = new Arm(new ArmIOSparkMax());
    }  else {
      DriveIOSim driveSim = new DriveIOSim();
      tracao = new Drive(driveSim, new GyroIOSim(driveSim));
      vision = new Vision(tracao::addVisionMeasurement, new VisionIO() {});
      elevator = new Elevator(new ElevatorIOSim());
      intake = new Intake(new IntakeIOSim());
      arm = new Arm(new ArmIOSim());
        arenaSimulada = new ArenaSimulada(
        driveSim::getPoseReal,
        () -> elevator.getPositionMeters() - ElevatorConstants.POSITION_OFFSET_METERS,
        () -> arm.getPositionMeters() - ArmConstants.POSITION_OFFSET_METERS);
    }
    
    NamedCommands.registerCommand("Esperar1s", Commands.waitSeconds(1));
    NamedCommands.registerCommand("GirarPara0", new GirarPara(tracao, 0).withTimeout(3));
    NamedCommands.registerCommand("GirarPara180", new GirarPara(tracao, 180).withTimeout(3));
    NamedCommands.registerCommand("GirarPara-90", new GirarPara(tracao, -90).withTimeout(3));
    
    NamedCommands.registerCommand("AlinharID1", Alinhar.comTag(tracao, 1, 0.50));
    NamedCommands.registerCommand("AlinharID2", Alinhar.comTag(tracao, 2, 0.50));
    NamedCommands.registerCommand("AlinharID3", Alinhar.comTag(tracao, 3, 0.50));
    NamedCommands.registerCommand("AlinharID4", Alinhar.comTag(tracao, 4, 0.50));
    NamedCommands.registerCommand("AlinharID5", Alinhar.comTag(tracao, 5, 0.50));
    NamedCommands.registerCommand("AlinharID6", Alinhar.comTag(tracao, 6, 0.50));

    NamedCommands.registerCommand("AlinharDoca", Alinhar.Closer(tracao,FieldConstants.TARGET_DOCK));
    
    NamedCommands.registerCommand("LevantarMesa",Commands.parallel(Commands.runOnce(() -> elevator.setScoringMode(ScoringMode.TABLE)),elevator.goToScorePositionCommand(),arm.setModeCommand(true)));
    NamedCommands.registerCommand("LevantarDoca",Commands.parallel(Commands.runOnce(() -> elevator.setScoringMode(ScoringMode.DOCK)),elevator.goToScorePositionCommand(),arm.setModeCommand(true)));
    NamedCommands.registerCommand("ResetarElevador", elevator.stowCommand());

    NamedCommands.registerCommand("Intake", intake.startEnd(() -> intake.setMode(true),() -> intake.setMode(false)));
    NamedCommands.registerCommand("SoltarBlocos",Commands.runOnce(() -> {if (arenaSimulada != null) {arenaSimulada.soltar();}}));
    NamedCommands.registerCommand("PontuarBraco", Commands.sequence(arm.setModeCommand(true), Commands.waitUntil(() -> Math.abs(arm.getPositionMeters() - ArmConstants.SCORING_METERS) < ArmConstants.TOLERANCE_METERS).withTimeout(3),
    Commands.runOnce(() -> { if (arenaSimulada != null) arenaSimulada.soltar(); })));
    NamedCommands.registerCommand("Recolher", Commands.parallel(arm.setModeCommand(false),Commands.waitUntil(() -> Math.abs(arm.getPositionMeters() - ArmConstants.POSITION_OFFSET_METERS)< ArmConstants.TOLERANCE_METERS).withTimeout(2),elevator.stowCommand().withTimeout(2)));

    autos = AutoBuilder.buildAutoChooser("Auto1 - UP RED");
    SmartDashboard.putData("autos", autos);

    configureBindings();
  }

  private void configureBindings() {
    tracao.setDefaultCommand(tracao.run(() -> {
          double speed = MathUtil.applyDeadband(-controle.getLeftY() * 0.8, 0.1);
          double rotacao = MathUtil.applyDeadband(-controle.getRightX() * 0.8, 0.1);
          tracao.arcade(speed, rotacao);
        }));
//-------------------------------------------------------------------------------    
    // controle.povUp().whileTrue(CaracterizarFF.medir(tracao));
    // controle.povDown().whileTrue(MedirTrackwidth.medir(tracao));
//-------------------------------------------------------------------------------
    controle.povUp().onTrue(elevator.setScoringModeCommand(ScoringMode.TABLE));
    controle.povDown().onTrue(elevator.setScoringModeCommand(ScoringMode.DOCK));
    controle.y().onTrue(elevator.goToScorePositionCommand());
    controle.x().onTrue(elevator.goToUnloadPositionCommand());      
    controle.b().onTrue(elevator.stowCommand());
//-------------------------------------------------------------------------------
    controle.a().onTrue(intake.setAlterModeCommand());
//-------------------------------------------------------------------------------
    controle.rightBumper().whileTrue(Alinhar.Closer(tracao, FieldConstants.TARGET_TABLE));
    controle.leftBumper().whileTrue(Alinhar.Closer(tracao,FieldConstants.TARGET_DOCK));
//-------------------------------------------------------------------------------
    controle.povLeft().onTrue(arm.setAlterModeCommand());
//--------------------------------------------------------------------------------  
    if (arenaSimulada != null) {
    controle.povRight().onTrue(Commands.runOnce(arenaSimulada::soltar));
  }
}
  private Command lastAuto = null;

  public void positionAtTheBeginningOfTheAuto() {
    Command auto = autos.getSelected();
    if (auto != lastAuto && auto instanceof PathPlannerAuto autoPP) {
      tracao.resetPose(autoPP.getStartingPose());
    }
    lastAuto = auto;
  }
  
  /** Poses das 4 partes que se mexem no modelo 3D (pasta Robot_FederalForce do AdvantageScope). */
  public void publicarComponentes() {
    double h = elevator.getPositionMeters() - ElevatorConstants.POSITION_OFFSET_METERS; // quanto o carro subiu
    double braco = arm.getPositionMeters() - ArmConstants.POSITION_OFFSET_METERS;       // quanto o caixote andou
    Logger.recordOutput("Robo/Componentes", new Pose3d[] {
        new Pose3d(0, 0, h / ElevatorConstants.STAGE_MULTIPLIER, new Rotation3d()),        // model_0: estagio do elevador
        new Pose3d(0, 0, h, new Rotation3d()),                                             // model_1: carro + base do braco
        new Pose3d(braco * ArmConstants.MIDDLE_STAGE_FRACTION, 0, h, new Rotation3d()),    // model_2: estagio do meio
        new Pose3d(braco, 0, h, new Rotation3d())                                          // model_3: estagio de dentro + caixote
    });
  }

  public void atualizarSimulacao() {
  if (arenaSimulada != null) {
    arenaSimulada.setIntakeLigado(intake.atOnAndOff());
    arenaSimulada.atualizar();
  }
}

  public Command getAutonomousCommand() {
    return autos.getSelected();
  }
}


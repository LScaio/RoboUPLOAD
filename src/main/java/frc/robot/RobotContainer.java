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
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.Alinhar;
import frc.robot.commands.GirarPara;
import frc.robot.commands.Superstructure;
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
import frc.robot.subsystems.endEffector.EndEffector;
import frc.robot.subsystems.endEffector.EndEffectorIOSim;
import frc.robot.subsystems.endEffector.EndEffectorIOSparkMax;
import frc.robot.simulation.ArenaSimulada;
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
  EndEffector endEffector;

  private ArenaSimulada arenaSimulada = null;

  CommandXboxController pilotControl = new CommandXboxController(Constants.PILOT_CONTROL); 
  CommandXboxController operatorControl = new CommandXboxController(Constants.OPERATOR_CONTROL);

  Trigger isTableMode = new Trigger(() -> elevator.getScoringMode() == Elevator.ScoringMode.TABLE);

  private boolean canRetract = false;
  Trigger canRetractTrigger = new Trigger(() -> canRetract);

  private final SendableChooser<Command> autos;

  public RobotContainer() {
    if (RobotBase.isReal()) {
      tracao = new Drive(new DriveIOSparkMax(), new GyroIOPigeon2());
      elevator = new Elevator(new ElevatorIOSparkMax());
      intake = new Intake(new IntakeIOSparkMax());
      // endEffector = new EndEffector(new EndEffectorIOSparkMax());
      vision = new Vision(tracao::addVisionMeasurement, new VisionIOLimelight(VisionConstats.NOME_LIMELIGHT, () -> tracao.getPose().getRotation()));
      arm = new Arm(new ArmIOSparkMax());
    }  else {
      DriveIOSim driveSim = new DriveIOSim();
      tracao = new Drive(driveSim, new GyroIOSim(driveSim));
      vision = new Vision(tracao::addVisionMeasurement, new VisionIO() {});
      elevator = new Elevator(new ElevatorIOSim());
      intake = new Intake(new IntakeIOSim());
      arm = new Arm(new ArmIOSim());
      // EndEffectorIOSim endEffectorSim = new EndEffectorIOSim();
      // endEffector = new EndEffector(endEffectorSim);
      //   arenaSimulada = new ArenaSimulada(
      // driveSim::getPoseReal,
      // () -> elevator.getPositionMeters() - ElevatorConstants.POSITION_OFFSET_METERS,
      // () -> arm.getPositionMeters() - ArmConstants.POSITION_OFFSET_METERS);
      // arenaSimulada.setEndEffectorSim(endEffectorSim);
    }
    
    elevator.setMinimumHeight(() -> arm.getPositionMeters() > ArmConstants.RETRACT_SAFE_METERS ? ElevatorConstants.MINIMUM_ARM_HEIGHT : ElevatorConstants.MIN_HEIGHT_METERS);
    
    NamedCommands.registerCommand("Esperar1s", Commands.waitSeconds(1));
    NamedCommands.registerCommand("GirarPara0", new GirarPara(tracao, 0).withTimeout(3));
    NamedCommands.registerCommand("GirarPara180", new GirarPara(tracao, 180).withTimeout(3));
    NamedCommands.registerCommand("GirarPara125", new GirarPara(tracao, 125).withTimeout(3));
    NamedCommands.registerCommand("GirarPara55", new GirarPara(tracao, 55).withTimeout(3));
    NamedCommands.registerCommand("GirarPara-90", new GirarPara(tracao, -90).withTimeout(3));
    NamedCommands.registerCommand("GirarPara90", new GirarPara(tracao, 90).withTimeout(3));
    
    NamedCommands.registerCommand("AlinharID1", Alinhar.comTag(tracao, 101, 0.50));
    NamedCommands.registerCommand("AlinharID2", Alinhar.comTag(tracao, 102, 0.50));
    NamedCommands.registerCommand("AlinharID3", Alinhar.comTag(tracao, 103, 0.50));
    NamedCommands.registerCommand("AlinharID4", Alinhar.comTag(tracao, 104, 0.50));
    NamedCommands.registerCommand("AlinharID5", Alinhar.comTag(tracao, 105, 0.50));
    NamedCommands.registerCommand("AlinharID6", Alinhar.comTag(tracao, 106, 0.50));

    NamedCommands.registerCommand("AlinharDoca", Alinhar.Closer(tracao,FieldConstants.TARGET_DOCK));

    Runnable dropsim = () -> {
      if (arenaSimulada != null) 
        arenaSimulada.soltar(); 
    };
    
    NamedCommands.registerCommand("LevantarMesa", Superstructure.raise(elevator,arm,ScoringMode.TABLE));
    NamedCommands.registerCommand("LevantarDoca", Superstructure.raise(elevator, arm, ScoringMode.DOCK));
    NamedCommands.registerCommand("Recolher", Superstructure.retract(elevator, arm));
    NamedCommands.registerCommand("PontuarBraco", Superstructure.drop(elevator, arm, endEffector, dropsim));

    NamedCommands.registerCommand("Intake", Commands.waitUntil(() -> elevator.getPositionMeters() < ElevatorConstants.POSITION_OFFSET_METERS + 0.05).andThen(intake.runIntakeCommand()));

    autos = AutoBuilder.buildAutoChooser("Auto1 - UP RED");
    SmartDashboard.putData("autos", autos);

    configureBindings();
  }

  private void configureBindings() {
    tracao.setDefaultCommand(tracao.run(() -> {
      double speed = MathUtil.applyDeadband(-pilotControl.getLeftY() * 0.8, 0.1);
      double rotacao = MathUtil.applyDeadband(-pilotControl.getRightX() * 0.8, 0.1);
      tracao.arcade(speed, rotacao);
    }));

    pilotControl.rightBumper().whileTrue(Alinhar.Closer(tracao, FieldConstants.TARGET_TABLE));
    pilotControl.leftBumper().whileTrue(Alinhar.Closer(tracao, FieldConstants.TARGET_DOCK));
//-------------------------------------------------------------------------------
    // new Trigger(() -> endEffector.isFull() && endEffector.hasBlockAtCorridor())
    // .onTrue(
    //   Commands.parallel(
    //   endEffector.ejectIntrusiveBlockCommand(),
    //   Commands.sequence(
    //   Commands.waitSeconds(0.10),
    //   intake.reverseCommand().until(() -> !endEffector.hasBlockAtCorridor()))));
//--------------------------------------------------------------------------------  
    // operatorControl.a().onTrue(
    //   Commands.sequence(
    //     intake.runIntakeCommand().until(endEffector::isFull),
    //     elevator.goToScorePositionCommand(),
    //     arm.setModeCommand(true)
    //   )
    // );
    
    // operatorControl.rightTrigger()
    //   .onTrue(Commands.runOnce(() -> canRetract = true))
    //   .whileTrue(
    //     Commands.parallel(
    //       endEffector.downloadCommand(),
    //       elevator.goToUnloadPositionCommand()
    //     )
    //   );

    // operatorControl.b().and(canRetractTrigger).onTrue(
    //   Commands.sequence(
    //     Commands.runOnce(() -> canRetract = false),
    //     arm.setModeCommand(false),
    //     Commands.waitUntil(arm::atGoal),
    //     elevator.stowCommand()
    //   )
    // );

    operatorControl.a().onTrue(elevator.goToScorePositionCommand());
    operatorControl.y().onTrue(elevator.goToUnloadPositionCommand());

    operatorControl.x().toggleOnTrue(intake.runIntakeCommand());
    operatorControl.b().toggleOnTrue(intake.reverseCommand());

    operatorControl.povUp().onTrue(elevator.setScoringModeCommand(ScoringMode.TABLE));
    operatorControl.povDown().onTrue(elevator.setScoringModeCommand(ScoringMode.DOCK));
//--------------------------------------------------------------------------------  
    if (arenaSimulada != null) {
    operatorControl.rightTrigger().onTrue(Commands.runOnce(arenaSimulada::soltar));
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
  
  
  public void publicarComponentes() {
    double h = elevator.getPositionMeters() - ElevatorConstants.POSITION_OFFSET_METERS; 
    double braco = arm.getPositionMeters() - ArmConstants.POSITION_OFFSET_METERS;       
    Logger.recordOutput("Robo/Componentes", new Pose3d[] {
        new Pose3d(0, 0, h / ElevatorConstants.STAGE_MULTIPLIER, new Rotation3d()),        
        new Pose3d(0, 0, h, new Rotation3d()),                                             
        new Pose3d(braco * ArmConstants.MIDDLE_STAGE_FRACTION, 0, h, new Rotation3d()),    
        new Pose3d(braco, 0, h, new Rotation3d())                                          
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


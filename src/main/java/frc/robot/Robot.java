package frc.robot;


import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

public class Robot extends LoggedRobot {

  private RobotContainer robotContainer;
  private Command commandAutonomos;

  private final Timer timer = new Timer();

  @Override
  public void robotInit() {
    Logger.recordMetadata("Equipe", String.valueOf(Constants.TEAM_NUMBER));
    Logger.recordMetadata("Robo", Constants.ROBOT_TYPE.toString());

    switch (Constants.getMode()) {
      case REAL -> {
        
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> Logger.addDataReceiver(new NT4Publisher());
      case REPLAY -> {
        
        setUseTiming(false);
        String log = org.littletonrobotics.junction.LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(log));
        Logger.addDataReceiver(new WPILOGWriter(org.littletonrobotics.junction.LogFileUtil.addPathSuffix(log, "_replay")));
      }
    }

    Logger.start();

    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
    robotContainer.publicarComponentes();
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {
    robotContainer.positionAtTheBeginningOfTheAuto();
  }

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    System.out.println("Autonomo começou");
    commandAutonomos = robotContainer.getAutonomousCommand();
    timer.restart();
    if(commandAutonomos != null) {
      CommandScheduler.getInstance().schedule(commandAutonomos);
    }
  }

  @Override
  public void autonomousPeriodic() {
    if (timer.hasElapsed(Constants.TEMPO_AUTONOMO) && commandAutonomos != null && commandAutonomos.isScheduled()) {
      commandAutonomos.cancel();
    }
  }

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopInit() {
    if (commandAutonomos != null) {
      commandAutonomos.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}

  @Override
  public void simulationPeriodic() {
  robotContainer.atualizarSimulacao();
}
}

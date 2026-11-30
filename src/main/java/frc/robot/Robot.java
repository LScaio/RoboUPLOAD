package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {

  RobotContainer robot = new RobotContainer();
  private Command commandAutonomos;

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {
    robot.positionAtTheBeginningOfTheAuto();
  }

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    System.out.println("Autonomo começou");
    commandAutonomos = robot.getAutonomousCommand();
    if(commandAutonomos != null) {
      CommandScheduler.getInstance().schedule(commandAutonomos);
    }
  }

  @Override
  public void autonomousPeriodic() {}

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
}

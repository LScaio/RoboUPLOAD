package frc.robot;
import edu.wpi.first.wpilibj.RobotBase;

public class Constants {

    private Constants() {}

    public enum RobotType {
    COMPETITION
    }
    
    public static final RobotType ROBOT_TYPE = RobotType.COMPETITION;

    public static final double LOOP_PERIOD_SECONDS = 0.02;

    public static final int TEAM_NUMBER = 10466;

    public static final int PILOT_CONTROL = 0;
    public static final int OPERATOR_CONTROL = 1;

    public static final int TEMPO_AUTONOMO = 40;

    public enum Mode {
    REAL,
    SIM,
    REPLAY
  }

  private static final Mode SIMULATION_MODE = Mode.SIM;

  public static Mode getMode() {
    if (RobotBase.isReal()) {
      return Mode.REAL;
    }
    return SIMULATION_MODE;
  }




}

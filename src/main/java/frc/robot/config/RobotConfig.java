package frc.robot.config;

import frc.robot.Constants;


public final class RobotConfig {

  private RobotConfig() {}

  
  public record DriveHardware(
      int leftLeaderCanId,
      int leftFollowerCanId,
      int rightLeaderCanId,
      int rightFollowerCanId,
      boolean leftInverted,
      boolean rightInverted,
      double encoderPulsesPerRevolution) {}

  public static DriveHardware getDriveHardware() {
    return switch (Constants.ROBOT_TYPE) {
      case COMPETITION ->
          new DriveHardware(1, 2, 3, 4, false, true, 4096.0);
    };
  }
}
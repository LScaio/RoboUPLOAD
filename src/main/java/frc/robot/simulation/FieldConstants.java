package frc.robot.simulation;

import java.io.IOException;
import java.util.List;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;


public final class FieldConstants {

  private FieldConstants() {}

  public static final double FIELD_LENGTH_METERS = 7.0;
  public static final double FIELD_WIDTH_METERS = 7.0;

  public static final double MAX_BLOCK_STACK_METERS = 0.33;
  public static final double HEIGHT_TABLE_METERS = 0.75;
  public static final double HEIGHT_DOCK_METERS = 0.30;

  public static final Pose2d ROBOT_START_POSE = new Pose2d(6.480, 6.472, Rotation2d.fromDegrees(0));

  public static final AprilTagFieldLayout tags = carregarTags();

  private static AprilTagFieldLayout carregarTags() {
    try{
      return new AprilTagFieldLayout(Filesystem.getDeployDirectory().toPath().resolve("apriltags/upload.json"));
    } catch (IOException e) {
      DriverStation.reportError("Nao consegui ler apriltags/upload.json", e.getStackTrace());
      return new AprilTagFieldLayout(List.of(), FIELD_LENGTH_METERS, FIELD_WIDTH_METERS);
    }
  }
}

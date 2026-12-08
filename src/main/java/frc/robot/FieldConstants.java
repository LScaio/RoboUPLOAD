package frc.robot;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;


public final class FieldConstants {

  private FieldConstants() {}

  public static final double FIELD_LENGTH_METERS = 7.0;
  public static final double FIELD_WIDTH_METERS = 7.0;

  public static final double MAX_BLOCK_STACK_METERS = 0.33;
  public static final double HEIGHT_TABLE_METERS = 0.75;
  public static final double HEIGHT_DOCK_METERS = 0.30;

  public static final double POSE_DOCK_Y = 0.60;

  public static final double[] POSES_DOCK_BLUE_X = {0.85, 1.35, 1.85, 2.35};
  public static final double[] POSES_DOCK_RED_X = {4.65, 5.15, 5.65, 6.15};

  public static final int[] APRIL_TABLE = {101,102,103,104,105,106};
  public static final int[] APRIL_DOCK = {107,108};

  public static final double DISTANCE_DOCA = 0.4;
  public static final double DISTANCE_MESA = 0.5;
  
  public static final AprilTagFieldLayout tags = carregarTags();
  
  public static final List<Pose2d> TARGET_DOCK = createDockTarget();
  public static final List<Pose2d> TARGET_TABLE = createTableTarget();

  public static List<Pose2d> createDockTarget() {
    List<Pose2d> alvos = new ArrayList<>();
    for(double x : POSES_DOCK_BLUE_X) alvos.add(forDockSpace(x));
    for(double x : POSES_DOCK_RED_X) alvos.add(forDockSpace(x));
    return List.copyOf(alvos);
  }

  public static List<Pose2d> createTableTarget() {
    List<Pose2d> alvos = new ArrayList<>();
    for(int id : APRIL_TABLE) {
      tags.getTagPose(id).ifPresent(t -> alvos.add(t.toPose2d().transformBy(new Transform2d(DISTANCE_MESA, 0.0, Rotation2d.k180deg))));
    } 
    return List.copyOf(alvos);
  }

  public static final Pose2d ROBOT_START_POSE = new Pose2d(6.480, 6.472, Rotation2d.fromDegrees(0));


  public static Pose2d forDockSpace(double SpaceX) {
    return new Pose2d(SpaceX, POSE_DOCK_Y + DISTANCE_DOCA, Rotation2d.fromDegrees(-90));
  }

  private static AprilTagFieldLayout carregarTags() {
    try{
      return new AprilTagFieldLayout(Filesystem.getDeployDirectory().toPath().resolve("apriltags/upload.json"));
    } catch (IOException e) {
      DriverStation.reportError("Nao consegui ler apriltags/upload.json", e.getStackTrace());
      return new AprilTagFieldLayout(List.of(), FIELD_LENGTH_METERS, FIELD_WIDTH_METERS);
    }
  }
}

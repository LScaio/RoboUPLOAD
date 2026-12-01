package frc.robot.subsystems.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPLTVController;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.simulation.FieldConstants;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import frc.robot.subsystems.drive.GyroIO.GyroIOInputs;

public class Drive extends SubsystemBase{

    private final DriveIO drive;
    private final GyroIO gyro;

    private final DriveIOInputs inputs = new DriveIO.DriveIOInputs();
    private final GyroIOInputs gyroinputs = new GyroIO.GyroIOInputs();

    private final DifferentialDriveKinematics cinematica = new DifferentialDriveKinematics(DriveConstants.TRACK_WIDTH_METERS);
    private final SimpleMotorFeedforward feedforward = new SimpleMotorFeedforward(DriveConstants.KS, DriveConstants.KV);
    private final PIDController pidSpeedLeft = new PIDController(DriveConstants.SPEED_KP, 0, 0);
    private final PIDController pidSpeedRight = new PIDController(DriveConstants.SPEED_KP, 0, 0);

    private final DifferentialDrivePoseEstimator odometria;
    private final Field2d campo = new Field2d();
    private final StructArrayPublisher<Pose3d> tagsSim = NetworkTableInstance.getDefault().getStructArrayTopic("Campo/Apriltags", Pose3d.struct).publish();

    private double potenciaMaxima = DriveConstants.VELOCIDADE_NORMAL;

    public Drive(DriveIO drive, GyroIO gyro) {
        this.drive = drive;
        this.gyro = gyro;

        drive.updateInputs(inputs);
        gyro.updateInputs(gyroinputs);
        
        odometria = new DifferentialDrivePoseEstimator(cinematica, getAngulo(), inputs.positionLeft,inputs.positonRight,FieldConstants.ROBOT_START_POSE,VecBuilder.fill(0.02,0.02,0.01),VecBuilder.fill(0.5,0.5,99999));
        SmartDashboard.putData("Campo", campo);

        campo.getObject("Apriltags").setPoses(FieldConstants.tags.getTags().stream().map(tag -> tag.pose.toPose2d()).toList());
        tagsSim.set(FieldConstants.tags.getTags().stream().map(tag -> tag.pose).toArray(Pose3d[]::new));
        
        configPathPlanner();
    }

    private void configPathPlanner() {
        RobotConfig config;
        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            DriverStation.reportError("PathPlanner: falhou ao ler settings.json", e.getStackTrace());
            return;
        }
        AutoBuilder.configure(this::getPose, this::resetPose, this::getSeedRobot, (Speed, ff) -> StraigtWithSpeed(Speed), new PPLTVController(0.02), config, () -> false, this);

        PathPlannerLogging.setLogActivePathCallback(poses -> campo.getObject("caminho").setPoses(poses));
        PathPlannerLogging.setLogTargetPoseCallback(alvo -> campo.getObject("alvo").setPose(alvo));
    }

    public ChassisSpeeds getSeedRobot() {
        return cinematica.toChassisSpeeds(new DifferentialDriveWheelSpeeds(inputs.velocityLeft, inputs.velocityRight));
    }

    public void StraigtWithSpeed(ChassisSpeeds speed) {
        DifferentialDriveWheelSpeeds rodas = cinematica.toWheelSpeeds(speed);

        double voltsLeft = feedforward.calculate(rodas.leftMetersPerSecond) + pidSpeedLeft.calculate(inputs.velocityLeft, rodas.leftMetersPerSecond);
        double voltsRight = feedforward.calculate(rodas.rightMetersPerSecond) + pidSpeedRight.calculate(inputs.velocityRight, rodas.rightMetersPerSecond);

        drive.setVolts(voltsLeft, voltsRight);
    }

    public void resetPose(Pose2d pose) {
        drive.resetPoseSimulation(pose);
        gyro.updateInputs(gyroinputs);
        odometria.resetPosition(getAngulo(),inputs.positionLeft,inputs.positonRight, pose);
    }

    @Override
    public void periodic() {
        drive.updateInputs(inputs);
        gyro.updateInputs(gyroinputs);

        odometria.update(getAngulo(), inputs.positionLeft, inputs.positonRight);
        campo.setRobotPose(getPose());

        SmartDashboard.putNumber("encoder direito", inputs.positonRight);
        SmartDashboard.putNumber("encoder esquedo", inputs.positionLeft);
        SmartDashboard.putNumber("Angulo", getAngulo().getDegrees());
        SmartDashboard.putNumber("Graus/seg", getVelocityGyro());
        SmartDashboard.putNumber("Pose X",getPose().getX());
        SmartDashboard.putNumber("Pose Y", getPose().getY());
        SmartDashboard.putNumber("Angulo pose", getPose().getRotation().getDegrees());
    }
    
    public void setTurbo(boolean ligado) {
        potenciaMaxima = ligado ? DriveConstants.VELOCIDADE_TURBO : DriveConstants.VELOCIDADE_NORMAL;
    }

    public Command commandTurbo() {
        return Commands.runEnd(
            () -> setTurbo(true),
            () -> setTurbo(false) );
    }

    public void setVolts(double left, double Right) {
        drive.setVolts(left, Right);
    }

    public void arcade(double straight,double rotation) {
        var lados = DifferentialDrive.arcadeDriveIK(straight,rotation,true);
        drive.setVolts(lados.left * potenciaMaxima * DriveConstants.COMPENSATION_VOLTAGE, lados.right * potenciaMaxima * DriveConstants.COMPENSATION_VOLTAGE);
    }

    public double mediaAtual() {
        return (inputs.positionLeft + inputs.positonRight) / 2;
    }

    public void parar(){
        drive.setVolts(0, 0);
    }

    public Rotation2d getAngulo() {
        return gyroinputs.angulo;
    }

    public double getVelocityGyro() {
        return gyroinputs.velocityGrausPorSeg;
    }

    public void zerarAngulo() {
        gyro.zerar();
    }

    public double velocidadeMedia() {
        return (inputs.velocityLeft + inputs.velocityRight) / 2.0;
    }

    public double getpositionRight() {
        return inputs.positonRight;
    }

    public double getPositionLeft() {
        return inputs.positionLeft;
    }

    public Pose2d getPose() {
        return odometria.getEstimatedPosition();
    }

    public void addVisionMeasurement(Pose2d poseVision, double horarioSeg, Matrix<N3, N1> confianca) {
        odometria.addVisionMeasurement(poseVision, horarioSeg,confianca);
    }

}
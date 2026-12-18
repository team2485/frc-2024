package frc.robot.subsystems.drive;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.BlueFieldConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.RedFieldConstants;
import frc.robot.Constants.Swerve;
import frc.robot.commands.Interpolation.ShotCalculator;

/**
 * Tracks the robot's field pose from wheel odometry and the gyro (no vision), and provides
 * the aiming / shot calculations that depend on that pose.
 *
 * <p>Without vision, the pose heading is exactly the gyro heading: any rotation drift here
 * comes from the gyro.
 */
public class PoseEstimation extends SubsystemBase {
  private static final double kFieldLengthMeters = 16.541;

  private final Supplier<Rotation2d> rotation;
  private final Supplier<SwerveModulePosition[]> modulePosition;
  private final Supplier<ChassisSpeeds> speeds;
  private final SwerveDriveOdometry odometry;
  private final Field2d field2d = new Field2d();

  private final ShotCalculator yawCalculator = new ShotCalculator();
  private final ShotCalculator pitchCalculator = new ShotCalculator();

  private final boolean isOnRed;

  public PoseEstimation(Supplier<Rotation2d> rotation, Supplier<SwerveModulePosition[]> modulePosition, Supplier<ChassisSpeeds> chassisSpeeds) {
    this.rotation = rotation;
    this.modulePosition = modulePosition;
    this.speeds = chassisSpeeds;

    odometry = new SwerveDriveOdometry(
        Swerve.swerveKinematics,
        rotation.get(),
        modulePosition.get(),
        new Pose2d());

    isOnRed = getFieldConstants().isOnRed();
  }

  public void addDashboardWidgets(ShuffleboardTab tab) {
    tab.add("Field", field2d).withPosition(0, 0).withSize(6, 4);
    tab.addString("Pose", this::getFormattedPose).withPosition(6, 2).withSize(2, 1);
  }

  @Override
  public void periodic() {
    odometry.update(rotation.get(), modulePosition.get());
    field2d.setRobotPose(odometry.getPoseMeters());
  }

  private String getFormattedPose() {
    var pose = getCurrentPose();
    return String.format("(%.3f, %.3f) %.2f radians", pose.getX(), pose.getY(), pose.getRotation().getRadians());
  }

  public Pose2d getCurrentPose() {
    var pos = odometry.getPoseMeters();

    if (pos.getX() < 0)
      pos = new Pose2d(new Translation2d(0, pos.getY()), pos.getRotation());
    if (pos.getX() > kFieldLengthMeters)
      pos = new Pose2d(new Translation2d(kFieldLengthMeters, pos.getY()), pos.getRotation());

    return pos;
  }

  public void setCurrentPose(Pose2d newPose) {
    odometry.resetPosition(rotation.get(), modulePosition.get(), newPose);
  }

  public void resetFieldPosition() {
    setCurrentPose(new Pose2d());
  }

  public double getDistanceToSpeaker() {
    return dist(getFieldConstants().getSpeakerPos(), getCurrentPose());
  }

  public double dist(Pose2d pos1, Pose2d pos2) {
    double xDiff = pos2.getX()-pos1.getX();
    double yDiff = pos2.getY()-pos1.getY();
    return Math.sqrt(xDiff*xDiff + yDiff*yDiff);
  }

  public double getAngleToSpeaker() {
    return getAngleToPos(getFieldConstants().getSpeakerPos());
  }

  public double getAngleToAmp() {
    return getAngleToPos(getFieldConstants().getAmpPos());
  }

  public double getAngleToPos(Pose2d pos) {
    double deltaY = pos.getY() - getCurrentPose().getY();
    double deltaX = pos.getX() - getCurrentPose().getX();
    return Rotation2d.fromRadians(Math.atan2(deltaY, deltaX)).getDegrees();
  }

  public double getAngleToSpeakerCalculated() {
    yawCalculator.setPositions(getCurrentPose().getTranslation(), getFieldConstants().getSpeakerAnglePos().getTranslation());
    yawCalculator.setVelocities(-1*speeds.get().vxMetersPerSecond*(isOnRed?-1:1), 0, -1*speeds.get().vyMetersPerSecond*(isOnRed?-1:1));

    //v[0] = forward v[1] = vertical v[2] = horizontal
    double[] velocities = yawCalculator.shoot();
    double x = velocities[0];
    double y = velocities[2];
    return Rotation2d.fromRadians(Math.atan2(y,x)).getDegrees();
  }

  public double getPivotAngleCalculated() {
    pitchCalculator.setPositions(getCurrentPose().getTranslation(), getFieldConstants().getSpeakerPos().getTranslation());
    pitchCalculator.setVelocities(speeds.get().vxMetersPerSecond*1.5*(isOnRed?-1:1), 0, 1.5*speeds.get().vyMetersPerSecond*(isOnRed?-1:1));

    //v[0] = forward v[1] = vertical v[2] = horizontal
    double[] velocities = pitchCalculator.shoot();
    double x = velocities[0];
    double y = velocities[2];
    double z = velocities[1];
    double phi = 90-Rotation2d.fromRadians(Math.acos(z/Math.sqrt((x*x)+(y*y)+(z*z)))).getDegrees();
    return map(phi, 54, 0, 0, .139);
  }

  private double map(double x, double in_min, double in_max, double out_min, double out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
  }

  public FieldConstants getFieldConstants() {
    if (DriverStation.getAlliance().get() == DriverStation.Alliance.Blue) {
      return new BlueFieldConstants();
    }
    return new RedFieldConstants();
  }
}

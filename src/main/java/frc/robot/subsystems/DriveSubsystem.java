// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;

public class DriveSubsystem extends SubsystemBase {
  // Kraken drive and SparkMax steering; WPILib handles chassis kinematics and odometry.
  private final MAXSwerveModule m_frontLeft = new MAXSwerveModule(
      DriveConstants.kFrontLeftDrivingCanId, DriveConstants.kFrontLeftTurningCanId,
      DriveConstants.kFrontLeftChassisAngularOffset);

  private final MAXSwerveModule m_rearLeft = new MAXSwerveModule(
      DriveConstants.kRearLeftDrivingCanId, DriveConstants.kRearLeftTurningCanId,
      DriveConstants.kBackLeftChassisAngularOffset);

  private final MAXSwerveModule m_frontRight = new MAXSwerveModule(
      DriveConstants.kFrontRightDrivingCanId, DriveConstants.kFrontRightTurningCanId,
      DriveConstants.kFrontRightChassisAngularOffset);

  private final MAXSwerveModule m_rearRight = new MAXSwerveModule(
      DriveConstants.kRearRightDrivingCanId, DriveConstants.kRearRightTurningCanId,
      DriveConstants.kBackRightChassisAngularOffset);

  private final Pigeon2 m_gyro = new Pigeon2(DriveConstants.kGyroCanId);
  private final FieldHeading m_fieldHeading = new FieldHeading(DriveConstants.kGyroReversed);
  private double m_pendingHeadingDegrees = DriveConstants.kStartingHeadingDegrees;
  private double m_headingReferenceTimestampSeconds = Double.POSITIVE_INFINITY;
  private boolean m_headingInitialized;
  private boolean m_gyroHealthy;

  // Odometry class for tracking robot pose
  private final SwerveDriveOdometry m_odometry =
      new SwerveDriveOdometry(
          DriveConstants.kDriveKinematics,
          Rotation2d.fromDegrees(DriveConstants.kStartingHeadingDegrees),
          new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
          },
          DriveConstants.kStartingPose);

  /** Creates a new DriveSubsystem. */
  public DriveSubsystem() {
    BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.kGyroUpdateFrequencyHz,
        m_gyro.getYaw(), m_gyro.getAngularVelocityZWorld());
  }

  @Override
  public void periodic() {
    var yaw = m_gyro.getYaw(false);
    var turnRate = m_gyro.getAngularVelocityZWorld(false);
    m_gyroHealthy = BaseStatusSignal.refreshAll(yaw, turnRate).isOK()
        && yaw.getTimestamp().getLatency() <= DriveConstants.kMaxGyroSignalAgeSeconds
        && turnRate.getTimestamp().getLatency() <= DriveConstants.kMaxGyroSignalAgeSeconds
        && Double.isFinite(yaw.getValueAsDouble())
        && Double.isFinite(turnRate.getValueAsDouble());

    // Anchor the first healthy reading to the configured field heading, rather than boot-time zero.
    if (m_gyroHealthy && !m_headingInitialized) {
      m_fieldHeading.reset(yaw.getValueAsDouble(), m_pendingHeadingDegrees);
      m_headingReferenceTimestampSeconds = Timer.getFPGATimestamp();
      m_headingInitialized = true;
    }
    if (hasValidHeading()) {
      m_odometry.update(
          getHeadingRotation2d(),
          new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
          });
    }
    SmartDashboard.putBoolean("Drive/HasValidHeading", hasValidHeading());
    SmartDashboard.putNumber("Drive/HeadingDegrees", getHeading());
    SmartDashboard.putNumber("Drive/TurnRateDegreesPerSecond", getTurnRate());
    SmartDashboard.putNumber("Drive/OdometryXMeters", getPose().getX());
    SmartDashboard.putNumber("Drive/OdometryYMeters", getPose().getY());
  }

  /**
   * Returns the currently-estimated pose of the robot.
   *
   * @return The pose.
   */
  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  /**
   * Resets the odometry to the specified pose.
   *
   * @param pose The pose to which to set the odometry.
   */
  public void resetOdometry(Pose2d pose) {
    if (!Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getRotation().getRadians())) {
      throw new IllegalArgumentException("Starting pose must be finite");
    }
    m_pendingHeadingDegrees = pose.getRotation().getDegrees();
    m_headingInitialized = false;
    m_headingReferenceTimestampSeconds = Double.POSITIVE_INFINITY;
    if (m_gyroHealthy) {
      m_fieldHeading.reset(m_gyro.getYaw(false).getValueAsDouble(), m_pendingHeadingDegrees);
      m_headingReferenceTimestampSeconds = Timer.getFPGATimestamp();
      m_headingInitialized = true;
    }
    m_odometry.resetPosition(
        pose.getRotation(),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
        },
        pose);
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed Speed of the robot in the x direction (forward).
   * @param ySpeed Speed of the robot in the y direction (sideways).
   * @param rot Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y speeds are relative to the field.
   */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    if (fieldRelative && !hasValidHeading()) {
      m_frontLeft.stop();
      m_frontRight.stop();
      m_rearLeft.stop();
      m_rearRight.stop();
      return;
    }
    var swerveModuleStates =
        DriveConstants.kDriveKinematics.toSwerveModuleStates(
            ChassisSpeeds.discretize(
                fieldRelative
                    ? ChassisSpeeds.fromFieldRelativeSpeeds(
                        xSpeed, ySpeed, rot, getHeadingRotation2d())
                    : new ChassisSpeeds(xSpeed, ySpeed, rot),
                DriveConstants.kDrivePeriod));
    SwerveDriveKinematics.desaturateWheelSpeeds(
        swerveModuleStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_rearLeft.setDesiredState(swerveModuleStates[2]);
    m_rearRight.setDesiredState(swerveModuleStates[3]);
  }

  /**
   * Sets the swerve ModuleStates.
   *
   * @param desiredStates The desired SwerveModule states.
   */
  public void setModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(desiredStates[0]);
    m_frontRight.setDesiredState(desiredStates[1]);
    m_rearLeft.setDesiredState(desiredStates[2]);
    m_rearRight.setDesiredState(desiredStates[3]);
  }

  /** Resets the drive encoders to currently read a position of 0. */
  public void resetEncoders() {
    Pose2d currentPose = getPose();
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
    resetOdometry(currentPose);
  }

  /** Reanchors the heading to zero; use when the robot is physically facing the red wall. */
  public void zeroHeading() {
    resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.kZero));
  }

  /**
   * Returns the heading of the robot.
   *
   * @return field heading in [0, 360), or NaN until a healthy Pigeon reading is available
   */
  public double getHeading() {
    return hasValidHeading()
        ? m_fieldHeading.getHeading(m_gyro.getYaw(false).getValueAsDouble()) : Double.NaN;
  }

  public Rotation2d getHeadingRotation2d() {
    return Rotation2d.fromDegrees(getHeading());
  }

  public boolean hasValidHeading() {
    return m_headingInitialized && m_gyroHealthy;
  }

  /** Vision captured before this field-reference change must be discarded. */
  public double getHeadingReferenceTimestampSeconds() {
    return m_headingReferenceTimestampSeconds;
  }

  /**
   * Returns the turn rate of the robot.
   *
   * @return CCW-positive degrees per second, or NaN when the gyro is unavailable
   */
  public double getTurnRate() {
    return hasValidHeading()
        ? m_fieldHeading.getTurnRate(m_gyro.getAngularVelocityZWorld(false).getValueAsDouble())
        : Double.NaN;
  }

  /** Field-reference math shared by odometry, field-relative driving, and MegaTag2. */
  static final class FieldHeading {
    private final double direction;
    private double offsetDegrees;

    FieldHeading(boolean reversed) {
      direction = reversed ? -1.0 : 1.0;
    }

    void reset(double rawYawDegrees, double fieldHeadingDegrees) {
      offsetDegrees = fieldHeadingDegrees - direction * rawYawDegrees;
    }

    double getHeading(double rawYawDegrees) {
      double heading = (direction * rawYawDegrees + offsetDegrees) % 360.0;
      return heading < 0.0 ? heading + 360.0 : heading;
    }

    double getTurnRate(double rawDegreesPerSecond) {
      return direction * rawDegreesPerSecond;
    }
  }
}

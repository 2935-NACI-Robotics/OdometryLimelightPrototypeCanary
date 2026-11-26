package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import frc.robot.Constants.DriveConstants;
import org.junit.jupiter.api.Test;

class FieldHeadingTest {
  @Test
  void anchorsAnArbitraryBootYawToTheKnownFieldHeading() {
    var heading = new DriveSubsystem.FieldHeading(false);
    heading.reset(123, 0);
    assertEquals(0, heading.getHeading(123), 1e-9);
    assertEquals(90, heading.getHeading(213), 1e-9);
    assertEquals(20, heading.getTurnRate(20), 1e-9);
  }

  @Test
  void normalizesNegativeAndMultipleTurnAngles() {
    var heading = new DriveSubsystem.FieldHeading(false);
    heading.reset(0, 0);
    assertEquals(350, heading.getHeading(-10), 1e-9);
    assertEquals(10, heading.getHeading(730), 1e-9);
  }

  @Test
  void configuredReversalAppliesToBothYawAndAngularVelocity() {
    var heading = new DriveSubsystem.FieldHeading(true);
    heading.reset(123, 180);
    assertEquals(180, heading.getHeading(123), 1e-9);
    assertEquals(270, heading.getHeading(33), 1e-9);
    assertEquals(20, heading.getTurnRate(-20), 1e-9);
  }

  @Test
  void reanchoringForAStartingPosePreservesSubsequentRelativeRotation() {
    var heading = new DriveSubsystem.FieldHeading(false);
    heading.reset(87, 270);
    assertEquals(270, heading.getHeading(87), 1e-9);
    assertEquals(280, heading.getHeading(97), 1e-9);
    heading.reset(97, 0);
    assertEquals(0, heading.getHeading(97), 1e-9);
  }

  @Test
  void wpilibOdometryUsesTheSameFieldHeadingAndResetConvention() {
    var heading = new DriveSubsystem.FieldHeading(false);
    heading.reset(40, 90);
    var odometry = new SwerveDriveOdometry(DriveConstants.kDriveKinematics,
        Rotation2d.fromDegrees(heading.getHeading(40)), positions(0),
        new Pose2d(4, 2, Rotation2d.fromDegrees(90)));
    Pose2d moved = odometry.update(Rotation2d.fromDegrees(heading.getHeading(40)), positions(1));
    assertEquals(4, moved.getX(), 1e-9);
    assertEquals(3, moved.getY(), 1e-9);

    heading.reset(40, 180);
    odometry.resetPosition(Rotation2d.fromDegrees(heading.getHeading(40)), positions(1),
        new Pose2d(2, 3, Rotation2d.fromDegrees(180)));
    moved = odometry.update(Rotation2d.fromDegrees(heading.getHeading(40)), positions(2));
    assertEquals(1, moved.getX(), 1e-9);
    assertEquals(3, moved.getY(), 1e-9);
    assertEquals(180, heading.getHeading(40), 1e-9);
  }

  private static SwerveModulePosition[] positions(double distanceMeters) {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(distanceMeters, Rotation2d.kZero),
      new SwerveModulePosition(distanceMeters, Rotation2d.kZero),
      new SwerveModulePosition(distanceMeters, Rotation2d.kZero),
      new SwerveModulePosition(distanceMeters, Rotation2d.kZero)
    };
  }
}

package frc.robot.subsystems;

import java.util.Objects;
import java.util.Optional;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.StringEntry;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.LimelightConstants;
import frc.robot.utils.LimelightHelpers;
import frc.robot.utils.MegaTag2Frame;

/**
 * Sends Pigeon heading to MegaTag2 and verifies same-frame AprilTag poses each scheduler loop.
 *
 * <p>All poses use WPILib's blue-origin field coordinates: meters and counterclockwise-positive
 * rotation, with zero degrees facing the red alliance wall. There is no legacy XY inversion.
 * Configure the camera's robot-space mounting pose and field map in the Limelight web UI first,
 * and enable JSON output in the pipeline Output tab for per-tag MegaTag2 agreement checking.
 *
 * <p>This subsystem supplies vision measurements; it does not yet combine them with wheel odometry.
 * A missing current measurement lets the future drivetrain continue using its odometry estimate.
 */
public class PoseEstimatorSubsystem extends SubsystemBase implements AutoCloseable {
  /** Immutable pose and capture time to pass together to WPILib's addVisionMeasurement(). */
  public record VisionMeasurement(
      Pose2d pose, double timestampSeconds, int tagCount, double latencyMs,
      double tagDisagreementMeters, double xyStdDevMeters) {
    /** Tunable uncertainty for a future SwerveDrivePoseEstimator.addVisionMeasurement() call. */
    public Matrix<N3, N1> stdDevs() {
      return VecBuilder.fill(xyStdDevMeters, xyStdDevMeters,
          LimelightConstants.kHeadingStdDevRadians);
    }
  }

  private final String m_cameraName;
  private final DoubleSupplier m_headingDegreesSupplier;
  private final DoubleSupplier m_turnRateDegreesPerSecondSupplier;
  private final DoubleSupplier m_headingReferenceTimestampSupplier;
  private final Field2d m_field = new Field2d();
  private final StringEntry m_jsonEntry;

  private Optional<VisionMeasurement> m_latestMeasurement = Optional.empty();
  private Optional<Pose2d> m_lastKnownPose = Optional.empty();
  private double m_lastProcessedTimestamp = Double.NEGATIVE_INFINITY;
  private long m_lastProcessedFrameIndex = -1;
  private long m_lastPublicationTimestamp = -1;
  private Optional<MegaTag2Frame> m_cachedFrame = Optional.empty();
  private double m_lastCheckTimestampSeconds = Double.NaN;
  private String m_validationStatus = "Waiting for MegaTag2 JSON";

  /**
   * Uses MegaTag2 with the drivetrain's Pigeon heading and turn rate.
   *
   * <p>Supply field-relative heading in degrees and turn rate in degrees per second. Both must be
   * counterclockwise-positive. Use the four-argument constructor when the heading reference can be
   * reset, so camera frames from before that reset are discarded.
   */
  public PoseEstimatorSubsystem(
      String cameraName,
      DoubleSupplier headingDegreesSupplier,
      DoubleSupplier turnRateDegreesPerSecondSupplier) {
    this(cameraName, headingDegreesSupplier, turnRateDegreesPerSecondSupplier,
        () -> Double.NEGATIVE_INFINITY);
  }

  /** Connects the drivetrain's heading-reference timestamp as well as its heading and turn rate. */
  public PoseEstimatorSubsystem(
      String cameraName,
      DoubleSupplier headingDegreesSupplier,
      DoubleSupplier turnRateDegreesPerSecondSupplier,
      DoubleSupplier headingReferenceTimestampSupplier) {
    m_cameraName = Objects.requireNonNull(cameraName);
    if (cameraName.isBlank()) {
      throw new IllegalArgumentException("A Limelight NetworkTables name is required");
    }
    m_headingDegreesSupplier = Objects.requireNonNull(headingDegreesSupplier);
    m_turnRateDegreesPerSecondSupplier = Objects.requireNonNull(turnRateDegreesPerSecondSupplier);
    m_headingReferenceTimestampSupplier = Objects.requireNonNull(headingReferenceTimestampSupplier);
    m_jsonEntry = LimelightHelpers.getLimelightNTTable(cameraName)
        .getStringTopic("json").getEntry("");
    LimelightHelpers.SetIMUMode(cameraName, LimelightConstants.kExternalGyroIMUMode);

    // The field marker retains the last accepted pose if vision becomes unavailable.
    SmartDashboard.putData("Limelight/Field", m_field);
    SmartDashboard.putBoolean("Limelight/UsingMegaTag2", true);
  }

  @Override
  public void periodic() {
    double now = Timer.getFPGATimestamp();
    m_lastCheckTimestampSeconds = now;
    updateMeasurement(now);

    SmartDashboard.putBoolean("Limelight/HasValidPose", hasValidPose());
    SmartDashboard.putNumber("Limelight/XMeters", getX());
    SmartDashboard.putNumber("Limelight/YMeters", getY());
    SmartDashboard.putNumber("Limelight/HeadingDegrees", getHeadingDegrees());
    SmartDashboard.putNumber("Limelight/TagCount", getTagCount());
    SmartDashboard.putNumber("Limelight/LatencyMs", getLatencyMs());
    SmartDashboard.putNumber("Limelight/TimestampSeconds", getTimestampSeconds());
    SmartDashboard.putNumber("Limelight/LastCheckTimestampSeconds", m_lastCheckTimestampSeconds);
    SmartDashboard.putString("Limelight/ValidationStatus", m_validationStatus);
    SmartDashboard.putNumber("Limelight/TagDisagreementMeters",
        getLatestMeasurement().map(VisionMeasurement::tagDisagreementMeters).orElse(Double.NaN));
    SmartDashboard.putNumber("Limelight/XYStdDevMeters",
        getLatestMeasurement().map(VisionMeasurement::xyStdDevMeters).orElse(Double.NaN));
  }

  /** Returns a usable recent camera pose, or empty when odometry should be used instead. */
  public Optional<Pose2d> getPose() {
    return getLatestMeasurement().map(VisionMeasurement::pose);
  }

  /**
   * Returns the current usable measurement with its latency-adjusted FPGA capture timestamp.
   *
   * <p>The same camera frame may be returned on several robot loops. Future fusion code should add
   * each timestamp only once. The pose describes capture time, not motion since that capture.
   */
  public Optional<VisionMeasurement> getLatestMeasurement() {
    return m_latestMeasurement.filter(
        measurement -> isFresh(measurement.timestampSeconds(), Timer.getFPGATimestamp())
            && measurement.timestampSeconds() >= m_headingReferenceTimestampSupplier.getAsDouble());
  }

  public double getLastCheckTimestampSeconds() {
    return m_lastCheckTimestampSeconds;
  }

  public String getValidationStatus() {
    return m_validationStatus;
  }

  /** Historical pose for inspection only; may be stale and is empty until the first accepted frame. */
  public Optional<Pose2d> getLastKnownPose() {
    return m_lastKnownPose;
  }

  public boolean hasValidPose() {
    return getLatestMeasurement().isPresent();
  }

  /** Current field X in meters, or NaN when no usable vision pose is available. */
  public double getX() {
    return getPose().map(Pose2d::getX).orElse(Double.NaN);
  }

  /** Current field Y in meters, or NaN when no usable vision pose is available. */
  public double getY() {
    return getPose().map(Pose2d::getY).orElse(Double.NaN);
  }

  /** Camera-reported heading in degrees, or NaN when no usable vision pose is available. */
  public double getHeadingDegrees() {
    return getPose().map(pose -> pose.getRotation().getDegrees()).orElse(Double.NaN);
  }

  /** FPGA capture time in seconds, or NaN when no usable vision pose is available. */
  public double getTimestampSeconds() {
    return getLatestMeasurement().map(VisionMeasurement::timestampSeconds).orElse(Double.NaN);
  }

  /** Number of AprilTags contributing to the usable pose; zero when vision is unavailable. */
  public int getTagCount() {
    return getLatestMeasurement().map(VisionMeasurement::tagCount).orElse(0);
  }

  /** Capture and processing latency in milliseconds, or NaN when vision is unavailable. */
  public double getLatencyMs() {
    return getLatestMeasurement().map(VisionMeasurement::latencyMs).orElse(Double.NaN);
  }

  private void updateMeasurement(double now) {
    double heading = m_headingDegreesSupplier.getAsDouble();
    double turnRate = m_turnRateDegreesPerSecondSupplier.getAsDouble();
    if (!Double.isFinite(heading) || !Double.isFinite(turnRate)) {
      reject("Waiting for a healthy field-relative gyro heading");
      return;
    }

    // Keep camera orientation current even when a high turn rate prevents accepting its pose.
    LimelightHelpers.SetRobotOrientation(
        m_cameraName, heading, turnRate, 0.0, 0.0, 0.0, 0.0);
    if (Math.abs(turnRate) > LimelightConstants.kMaxTurnRateDegreesPerSecond) {
      reject("Turn rate too high");
      return;
    }

    // One atomic JSON snapshot keeps the combined pose, all per-tag poses, and timing together.
    // Reading them from separate NetworkTables topics could accidentally mix camera frames.
    var snapshot = m_jsonEntry.getAtomic();
    if (snapshot.timestamp != m_lastPublicationTimestamp) {
      m_lastPublicationTimestamp = snapshot.timestamp;
      m_cachedFrame = MegaTag2Frame.parse(snapshot.value, snapshot.timestamp);
    }
    if (m_cachedFrame.isEmpty()) {
      reject("Missing or invalid MegaTag2 JSON/per-tag data; check pipeline JSON output");
      return;
    }
    MegaTag2Frame frame = m_cachedFrame.get();
    double headingReferenceTimestamp = m_headingReferenceTimestampSupplier.getAsDouble();
    if (Double.isNaN(headingReferenceTimestamp)
        || frame.timestampSeconds() < headingReferenceTimestamp) {
      reject("Capture predates the current field heading reference");
      return;
    }

    // Re-reading or republishing one camera frame must not give it a new capture time or weight.
    if (frame.frameIndex() == m_lastProcessedFrameIndex) {
      if (m_latestMeasurement.isPresent()
          && !isFresh(m_latestMeasurement.get().timestampSeconds(), now)) {
        reject("Stale camera frame");
      }
      return;
    }
    if (!isFresh(frame.timestampSeconds(), now)) {
      reject("Stale or future capture timestamp");
      return;
    }
    if (frame.timestampSeconds() <= m_lastProcessedTimestamp
        || (frame.frameIndex() < m_lastProcessedFrameIndex
            && now - m_lastProcessedTimestamp <= LimelightConstants.kMaxMeasurementAgeSeconds)) {
      reject("Out-of-order camera frame");
      return;
    }

    m_lastProcessedFrameIndex = frame.frameIndex();
    m_lastProcessedTimestamp = frame.timestampSeconds();
    m_latestMeasurement = verifyPose(frame, now);
    m_latestMeasurement.ifPresent(measurement -> {
      m_lastKnownPose = Optional.of(measurement.pose());
      m_field.setRobotPose(measurement.pose());
    });
  }

  /**
   * Verifies supplied XY, capture age, tag count, and agreement before exposing a pose to consumers.
   * Keeps Limelight's multi-tag solution, rejecting disagreement rather than inventing a new pose.
   * The uncertainty below is a tuning heuristic, not a calibrated accuracy guarantee.
   */
  private Optional<VisionMeasurement> verifyPose(MegaTag2Frame frame, double now) {
    if (!Double.isFinite(frame.pose().getX()) || !Double.isFinite(frame.pose().getY())
        || !Double.isFinite(frame.pose().getRotation().getRadians())
        || !isFresh(frame.timestampSeconds(), now) || frame.tagCount() <= 0
        || !Double.isFinite(frame.averageTagDistanceMeters())
        || !Double.isFinite(frame.tagDisagreementMeters())
        || !Double.isFinite(frame.combinedPoseResidualMeters())) {
      m_validationStatus = "Invalid pose or tag geometry";
      return Optional.empty();
    }
    if (frame.tagDisagreementMeters() > LimelightConstants.kMaxTagDisagreementMeters
        || frame.combinedPoseResidualMeters() > LimelightConstants.kMaxTagDisagreementMeters) {
      m_validationStatus = "Tags disagree with each other or the combined MegaTag2 pose";
      return Optional.empty();
    }
    if (frame.tagCount() == 1
        && frame.averageTagDistanceMeters() > LimelightConstants.kMaxSingleTagDistanceMeters) {
      m_validationStatus = "Single tag too far away";
      return Optional.empty();
    }

    // More agreeing tags lower uncertainty. Distance and disagreement increase it.
    double uncertainty = Math.max(LimelightConstants.kMinXYStdDevMeters,
        (LimelightConstants.kBaseXYStdDevMeters
            + LimelightConstants.kDistanceStdDevMetersPerMeter * frame.averageTagDistanceMeters()
            + Math.max(frame.tagDisagreementMeters(), frame.combinedPoseResidualMeters()))
        / Math.sqrt(frame.tagCount()));
    m_validationStatus = frame.tagCount() == 1
        ? "Valid single tag (no cross-tag check)" : "Valid tag agreement";
    return Optional.of(new VisionMeasurement(frame.pose(), frame.timestampSeconds(), frame.tagCount(),
        frame.latencyMs(), frame.tagDisagreementMeters(), uncertainty));
  }

  private void reject(String reason) {
    m_latestMeasurement = Optional.empty();
    m_validationStatus = reason;
  }

  private static boolean isFresh(double timestamp, double now) {
    double age = now - timestamp;
    return Double.isFinite(timestamp) && timestamp >= 0.0
        && age >= 0.0 && age <= LimelightConstants.kMaxMeasurementAgeSeconds;
  }

  @Override
  public void close() {
    CommandScheduler.getInstance().unregisterSubsystem(this);
    m_jsonEntry.close();
    m_field.close();
  }
}

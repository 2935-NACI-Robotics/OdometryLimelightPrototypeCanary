package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.*;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ArrayNode;
import com.fasterxml.jackson.databind.node.ObjectNode;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringEntry;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.Constants.LimelightConstants;
import frc.robot.utils.LimelightHelpers;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class PoseEstimatorSubsystemTest {
  private static final ObjectMapper JSON = new ObjectMapper();
  private static int cameraCount;
  private long frameIndex;
  private String cameraName;
  private PoseEstimatorSubsystem subsystem;
  private StringEntry jsonEntry;
  private final double[] gyro = {90.0, 15.0};

  @BeforeAll
  static void initializeSimulation() {
    assertTrue(HAL.initialize(500, 0));
    NetworkTableInstance.getDefault().startLocal();
  }

  @BeforeEach
  void prepareCamera() {
    SimHooks.pauseTiming();
    SimHooks.stepTiming(1.0);
    cameraName = "limelight-test-" + cameraCount++;
    subsystem = new PoseEstimatorSubsystem(cameraName, () -> gyro[0], () -> gyro[1]);
    jsonEntry = LimelightHelpers.getLimelightNTTable(cameraName).getStringTopic("json").getEntry("");
  }

  @AfterEach
  void cleanUpSubsystem() {
    subsystem.close();
    jsonEntry.close();
    SimHooks.resumeTiming();
  }

  @AfterAll
  static void stopNetworkTables() {
    NetworkTableInstance.getDefault().stopLocal();
  }

  @Test
  void noCameraDataDoesNotInventAnOriginPose() {
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
    assertTrue(subsystem.getPose().isEmpty());
    assertTrue(subsystem.getLastKnownPose().isEmpty());
    assertTrue(Double.isNaN(subsystem.getX()));
    assertTrue(Double.isNaN(subsystem.getY()));
    assertTrue(Double.isNaN(subsystem.getHeadingDegrees()));
    assertTrue(Double.isNaN(subsystem.getTimestampSeconds()));
    assertEquals(0, subsystem.getTagCount());
    assertTrue(subsystem.getValidationStatus().contains("JSON"));
  }

  @Test
  void readsBlueOriginPoseAndLatencyAdjustedCaptureTime() {
    double publishTime = Timer.getFPGATimestamp();
    publish(frame(1), publishTime);
    subsystem.periodic();

    assertTrue(subsystem.hasValidPose());
    assertEquals(5.0, subsystem.getX(), 1e-9);
    assertEquals(3.0, subsystem.getY(), 1e-9);
    assertEquals(90.0, subsystem.getHeadingDegrees(), 1e-9);
    assertEquals(publishTime - 0.06, subsystem.getTimestampSeconds(), 1e-6);
    assertEquals(60.0, subsystem.getLatencyMs(), 1e-9);
    assertEquals(1, subsystem.getTagCount());
    assertEquals(publishTime, subsystem.getLastCheckTimestampSeconds(), 1e-9);

    var measurement = subsystem.getLatestMeasurement().orElseThrow();
    assertEquals(subsystem.getPose().orElseThrow(), measurement.pose());
    assertEquals(measurement.xyStdDevMeters(), measurement.stdDevs().get(0, 0), 1e-9);
    assertEquals(LimelightConstants.kHeadingStdDevRadians, measurement.stdDevs().get(2, 0), 1e-9);
  }

  @Test
  void sendsChangingGyroHeadingEveryLoopEvenWithoutVision() {
    subsystem.periodic();
    assertArrayEquals(new double[] {90, 15, 0, 0, 0, 0},
        LimelightHelpers.getLimelightNTDoubleArray(cameraName, "robot_orientation_set"), 1e-9);
    gyro[0] = 125;
    gyro[1] = 30;
    SimHooks.stepTiming(0.02);
    subsystem.periodic();
    assertArrayEquals(new double[] {125, 30, 0, 0, 0, 0},
        LimelightHelpers.getLimelightNTDoubleArray(cameraName, "robot_orientation_set"), 1e-9);
    assertEquals(LimelightConstants.kExternalGyroIMUMode,
        LimelightHelpers.getLimelightNTDouble(cameraName, "imumode_set"), 1e-9);
  }

  @Test
  void losingTagsClearsCurrentPoseButRetainsTheHistoricalPose() {
    publish(frame(2));
    subsystem.periodic();
    var lastPose = subsystem.getPose().orElseThrow();

    SimHooks.stepTiming(0.02);
    publish(frame(0).put("v", 0));
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
    assertTrue(subsystem.getLatestMeasurement().isEmpty());
    assertTrue(Double.isNaN(subsystem.getX()));
    assertEquals(lastPose, subsystem.getLastKnownPose().orElseThrow());
  }

  @Test
  void frozenAndRepublishedFramesCannotRefreshTheCaptureTime() {
    ObjectNode sameFrame = frame(2);
    publish(sameFrame);
    subsystem.periodic();
    double captureTime = subsystem.getTimestampSeconds();
    SimHooks.stepTiming(0.2);
    publish(sameFrame);
    subsystem.periodic();
    assertEquals(captureTime, subsystem.getTimestampSeconds(), 1e-9);

    SimHooks.stepTiming(LimelightConstants.kMaxMeasurementAgeSeconds);
    assertFalse(subsystem.hasValidPose());
    publish(sameFrame);
    subsystem.periodic();
    assertTrue(subsystem.getPose().isEmpty());
    assertTrue(subsystem.getLastKnownPose().isPresent());
  }

  @Test
  void nearbyAgreeingTagsPassAndMoreTagsLowerUncertainty() {
    publish(frame(1));
    subsystem.periodic();
    double singleTagUncertainty = subsystem.getLatestMeasurement().orElseThrow().xyStdDevMeters();

    SimHooks.stepTiming(0.02);
    ObjectNode agreeing = frame(4);
    tagPose(agreeing, 1).set(0, JSON.getNodeFactory().numberNode(0.1));
    publish(agreeing);
    subsystem.periodic();
    var measurement = subsystem.getLatestMeasurement().orElseThrow();
    assertEquals(4, measurement.tagCount());
    assertEquals(0.1, measurement.tagDisagreementMeters(), 1e-9);
    assertTrue(measurement.xyStdDevMeters() < singleTagUncertainty);
    assertEquals("Valid tag agreement", subsystem.getValidationStatus());
  }

  @Test
  void disagreementRaisesUncertaintyAndExcessiveDisagreementRejectsThePose() {
    publish(frame(2));
    subsystem.periodic();
    double agreeingUncertainty = subsystem.getLatestMeasurement().orElseThrow().xyStdDevMeters();

    SimHooks.stepTiming(0.02);
    ObjectNode scattered = frame(2);
    tagPose(scattered, 1).set(0, JSON.getNodeFactory().numberNode(0.4));
    publish(scattered);
    subsystem.periodic();
    assertTrue(subsystem.getLatestMeasurement().orElseThrow().xyStdDevMeters() > agreeingUncertainty);

    SimHooks.stepTiming(0.02);
    ObjectNode conflicting = frame(2);
    tagPose(conflicting, 1).set(0, JSON.getNodeFactory().numberNode(2.0));
    publish(conflicting);
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
    assertTrue(subsystem.getValidationStatus().contains("disagree"));
  }

  @Test
  void agreeingTagsMustAlsoAgreeWithTheCombinedMegaTag2Solution() {
    ObjectNode inconsistent = frame(2);
    for (int i = 0; i < 2; i++) {
      tagPose(inconsistent, i).set(0, JSON.getNodeFactory().numberNode(2.0));
    }
    publish(inconsistent);
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
    assertTrue(subsystem.getValidationStatus().contains("disagree"));
  }

  @Test
  void rejectsDistantSingleTagsButAcceptsAgreeingDistantMultiTagFrames() {
    ObjectNode single = frame(1);
    ((ArrayNode) single.path("Fiducial").get(0).path("t6t_cs"))
        .set(2, JSON.getNodeFactory().numberNode(4.0));
    publish(single);
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());

    SimHooks.stepTiming(0.02);
    ObjectNode multiple = frame(2);
    for (int i = 0; i < 2; i++) {
      ((ArrayNode) multiple.path("Fiducial").get(i).path("t6t_cs"))
          .set(2, JSON.getNodeFactory().numberNode(4.0));
    }
    publish(multiple);
    subsystem.periodic();
    assertTrue(subsystem.hasValidPose());
    assertEquals(2, subsystem.getTagCount());
  }

  @Test
  void missingIndividualTagPosesCannotBeTreatedAsAgreement() {
    ObjectNode missing = frame(2);
    ((ObjectNode) missing.path("Fiducial").get(1)).remove("t6r_fs_orb");
    publish(missing);
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
  }

  @Test
  void tagCountMustMatchUniqueObservedTags() {
    publish(frame(2).put("botpose_tagcount", 3));
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());

    SimHooks.stepTiming(0.02);
    ObjectNode duplicates = frame(2);
    ((ObjectNode) duplicates.path("Fiducial").get(1)).put("fID", 1);
    publish(duplicates);
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
  }

  @Test
  void rejectsMissingXYMalformedJsonAndNonFiniteGeometry() {
    ObjectNode missingXY = frame(2);
    missingXY.set("botpose_orb_wpiblue", JSON.createArrayNode().add(5));
    ObjectNode badXY = frame(2);
    ((ArrayNode) badXY.path("botpose_orb_wpiblue")).set(0, JSON.getNodeFactory().numberNode(Double.NaN));
    ObjectNode badLatency = frame(2).put("cl", -1);
    ObjectNode badValidity = frame(2).put("v", 2);
    ObjectNode zeroGeometry = frame(2);
    ((ArrayNode) zeroGeometry.path("Fiducial").get(0).path("t6t_cs"))
        .set(2, JSON.getNodeFactory().numberNode(0));
    for (ObjectNode malformed : new ObjectNode[] {
        missingXY, badXY, badLatency, badValidity, zeroGeometry}) {
      publish(malformed);
      subsystem.periodic();
      assertTrue(subsystem.getPose().isEmpty());
      SimHooks.stepTiming(0.02);
    }
    jsonEntry.set("{invalid json", (long) (Timer.getFPGATimestamp() * 1_000_000));
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
  }

  @Test
  void rejectsStaleAndFutureCaptureTimes() {
    publish(frame(2).put("tl", 1000));
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());

    publish(frame(2), Timer.getFPGATimestamp() + 1.0);
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
  }

  @Test
  void rejectsOutOfOrderCaptureTimesAndRecoversOnANewerFrame() {
    publish(frame(2));
    subsystem.periodic();
    var firstPose = subsystem.getPose().orElseThrow();

    SimHooks.stepTiming(0.02);
    publish(frame(2).put("tl", 200.0));
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
    assertEquals(firstPose, subsystem.getLastKnownPose().orElseThrow());

    SimHooks.stepTiming(0.2);
    publish(frame(2));
    subsystem.periodic();
    assertTrue(subsystem.hasValidPose());
  }

  @Test
  void oldFrameIndicesAreRejectedButCameraRestartAfterTimeoutCanRecover() {
    ObjectNode first = frame(2).put("fidx", 100);
    publish(first);
    subsystem.periodic();
    assertTrue(subsystem.hasValidPose());

    SimHooks.stepTiming(0.02);
    publish(frame(2).put("fidx", 99));
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());

    SimHooks.stepTiming(1.0);
    publish(frame(2).put("fidx", 0));
    subsystem.periodic();
    assertTrue(subsystem.hasValidPose());
  }

  @Test
  void invalidAndFastGyroReadingsRejectVisionWhileValidNewFramesRecover() {
    gyro[1] = 400;
    publish(frame(2));
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
    // Orientation is still sent while spinning, even though the pose is rejected.
    assertArrayEquals(new double[] {90, 400, 0, 0, 0, 0},
        LimelightHelpers.getLimelightNTDoubleArray(cameraName, "robot_orientation_set"), 1e-9);

    gyro[1] = 10;
    SimHooks.stepTiming(0.02);
    publish(frame(2));
    subsystem.periodic();
    assertTrue(subsystem.hasValidPose());

    gyro[0] = Double.NaN;
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
    assertTrue(subsystem.getLastKnownPose().isPresent());
  }

  @Test
  void legacyResultsWrapperIsSupported() {
    ObjectNode wrapper = JSON.createObjectNode();
    wrapper.set("Results", frame(2));
    publish(wrapper);
    subsystem.periodic();
    assertTrue(subsystem.hasValidPose());
  }

  @Test
  void startupAndHeadingResetsDiscardFramesFromThePreviousHeadingReference() {
    subsystem.close();
    double[] referenceTimestamp = {Timer.getFPGATimestamp()};
    subsystem = new PoseEstimatorSubsystem(cameraName, () -> gyro[0], () -> gyro[1],
        () -> referenceTimestamp[0]);
    publish(frame(2)); // Its capture occurred 60ms before the heading was anchored.
    subsystem.periodic();
    assertFalse(subsystem.hasValidPose());
    assertTrue(subsystem.getValidationStatus().contains("heading reference"));

    SimHooks.stepTiming(0.1);
    publish(frame(2));
    subsystem.periodic();
    assertTrue(subsystem.hasValidPose());

    referenceTimestamp[0] = Timer.getFPGATimestamp();
    assertFalse(subsystem.hasValidPose()); // Invalidate immediately, before the next periodic call.
    subsystem.periodic(); // Even a previously accepted cached frame now predates the reset.
    assertFalse(subsystem.hasValidPose());
    SimHooks.stepTiming(0.1);
    publish(frame(2));
    subsystem.periodic();
    assertTrue(subsystem.hasValidPose());
  }

  private void publish(ObjectNode frame) {
    publish(frame, Timer.getFPGATimestamp());
  }

  private void publish(ObjectNode frame, double timestampSeconds) {
    jsonEntry.set(frame.toString(), (long) (timestampSeconds * 1_000_000));
  }

  private ObjectNode frame(int count) {
    ObjectNode result = JSON.createObjectNode();
    result.put("v", 1).put("fidx", frameIndex++).put("cl", 20).put("tl", 40)
        .put("botpose_tagcount", count);
    result.set("botpose_orb_wpiblue", array(5, 3, 0, 0, 0, 90));
    result.set("botpose_orb", array(0, 0, 0, 0, 0, 90));
    ArrayNode tags = result.putArray("Fiducial");
    for (int i = 0; i < count; i++) {
      ObjectNode tag = tags.addObject().put("fID", i + 1);
      tag.set("t6r_fs_orb", array(0, 0, 0, 0, 0, 90));
      tag.set("t6t_cs", array(0, 0, 2, 0, 0, 0));
    }
    return result;
  }

  private static ArrayNode tagPose(ObjectNode frame, int index) {
    return (ArrayNode) frame.path("Fiducial").get(index).path("t6r_fs_orb");
  }

  private static ArrayNode array(double... values) {
    ArrayNode array = JSON.createArrayNode();
    for (double value : values) {
      array.add(value);
    }
    return array;
  }
}

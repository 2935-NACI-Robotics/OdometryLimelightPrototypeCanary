package frc.robot.utils;

import java.io.IOException;
import java.util.HashSet;
import java.util.Optional;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/**
 * One atomic Limelight JSON result: blue-origin MegaTag2 pose and same-frame tag agreement.
 * Enable JSON output in the camera's pipeline Output tab. Missing per-tag MegaTag2 data is rejected.
 *
 * <p>Field names: https://docs.limelightvision.io/docs/docs-limelight/apis/json-results-specification
 */
public record MegaTag2Frame(
    Pose2d pose,
    double timestampSeconds,
    double latencyMs,
    long frameIndex,
    int tagCount,
    double tagDisagreementMeters,
    double combinedPoseResidualMeters,
    double averageTagDistanceMeters) {
  private static final ObjectMapper MAPPER = new ObjectMapper();

  /** Uses publication time minus capture/processing latency, as in LimelightHelpers' pose reader. */
  public static Optional<MegaTag2Frame> parse(String json, long publicationTimestampMicros) {
    if (json == null || json.isBlank() || publicationTimestampMicros <= 0) {
      return Optional.empty();
    }
    try {
      JsonNode result = MAPPER.readTree(json);
      if (result == null) {
        return Optional.empty();
      }
      // Older Limelight software wraps its results; current versions publish the object directly.
      if (result.has("Results")) {
        result = result.get("Results");
      }
      JsonNode valid = result.path("v");
      JsonNode bluePose = result.path("botpose_orb_wpiblue");
      JsonNode combinedPose = result.path("botpose_orb");
      JsonNode tags = result.path("Fiducial");
      JsonNode count = result.path("botpose_tagcount");
      JsonNode index = result.path("fidx");
      if (!((valid.isBoolean() && valid.asBoolean())
              || (valid.isNumber() && valid.asDouble() == 1.0))
          || !finiteArray(bluePose, 6) || !finiteArray(combinedPose, 6)
          || !finiteNumber(result.path("cl")) || result.path("cl").asDouble() < 0.0
          || !finiteNumber(result.path("tl")) || result.path("tl").asDouble() < 0.0
          || !count.isNumber() || !count.canConvertToInt() || count.asInt() <= 0
          || count.asDouble() != count.asInt()
          || !index.isIntegralNumber() || !index.canConvertToLong() || index.asLong() < 0
          || !tags.isArray() || tags.size() != count.asInt()) {
        return Optional.empty();
      }

      var ids = new HashSet<Integer>();
      double[] tagX = new double[tags.size()];
      double[] tagY = new double[tags.size()];
      double totalDistance = 0.0;
      double maxResidual = 0.0;
      for (int i = 0; i < tags.size(); i++) {
        JsonNode tag = tags.get(i);
        JsonNode id = tag.path("fID");
        JsonNode tagPose = tag.path("t6r_fs_orb");
        JsonNode cameraToTag = tag.path("t6t_cs");
        if (!id.isNumber() || !id.canConvertToInt() || id.asInt() <= 0
            || id.asDouble() != id.asInt() || !ids.add(id.asInt())
            || !finiteArray(tagPose, 6) || !finiteArray(cameraToTag, 6)) {
          return Optional.empty();
        }
        tagX[i] = tagPose.get(0).asDouble();
        tagY[i] = tagPose.get(1).asDouble();
        maxResidual = Math.max(maxResidual, Math.hypot(
            tagX[i] - combinedPose.get(0).asDouble(), tagY[i] - combinedPose.get(1).asDouble()));
        double distance = Math.hypot(Math.hypot(
            cameraToTag.get(0).asDouble(), cameraToTag.get(1).asDouble()),
            cameraToTag.get(2).asDouble());
        if (!Double.isFinite(distance) || distance <= 0.0) {
          return Optional.empty();
        }
        totalDistance += distance;
      }

      // Per-tag and combined native field positions share an origin. Distances between them are
      // independent of that origin; only these scalar distances leave the reader. No XY translation
      // or inversion is applied to the public pose, which comes directly from botpose_orb_wpiblue.
      double maxDisagreement = 0.0;
      for (int i = 0; i < tags.size(); i++) {
        for (int j = i + 1; j < tags.size(); j++) {
          maxDisagreement = Math.max(maxDisagreement,
              Math.hypot(tagX[i] - tagX[j], tagY[i] - tagY[j]));
        }
      }
      double latency = result.path("cl").asDouble() + result.path("tl").asDouble();
      return Optional.of(new MegaTag2Frame(
          new Pose2d(bluePose.get(0).asDouble(), bluePose.get(1).asDouble(),
              Rotation2d.fromDegrees(bluePose.get(5).asDouble())),
          publicationTimestampMicros / 1_000_000.0 - latency / 1_000.0,
          latency, index.asLong(), count.asInt(), maxDisagreement, maxResidual,
          totalDistance / tags.size()));
    } catch (IOException | IllegalArgumentException e) {
      return Optional.empty();
    }
  }

  private static boolean finiteNumber(JsonNode value) {
    return value.isNumber() && Double.isFinite(value.asDouble());
  }

  private static boolean finiteArray(JsonNode value, int length) {
    if (!value.isArray() || value.size() < length) {
      return false;
    }
    for (int i = 0; i < length; i++) {
      if (!finiteNumber(value.get(i))) {
        return false;
      }
    }
    return true;
  }
}

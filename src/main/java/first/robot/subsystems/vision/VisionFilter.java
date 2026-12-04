package first.robot.subsystems.vision;

import first.robot.subsystems.vision.io.VisionIO.PoseObservation;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/** Decides which camera poses are believable enough to use, and how much to trust those. */
final class VisionFilter {
  // Untuned. Neither robot has a camera to try them on.
  static final double MAX_AMBIGUITY = 0.3;
  // The robot stays on the floor. A pose far above or below it is a bad solve.
  static final double MAX_HEIGHT_ERROR_METERS = 0.75;
  // Standard deviations before stdDevs() scales them. Meters for x and y, radians for heading.
  static final double XY_STD_DEV = 0.02;
  static final double HEADING_STD_DEV = 0.06;

  enum Verdict {
    ACCEPTED,
    NO_TAGS,
    NOT_A_NUMBER,
    NO_DISTANCE,
    AMBIGUOUS,
    OFF_THE_FLOOR,
    OFF_THE_FIELD
  }

  private VisionFilter() {}

  static Verdict check(
      PoseObservation observation, double fieldLengthMeters, double fieldWidthMeters) {
    if (observation.tagCount() < 1) {
      return Verdict.NO_TAGS;
    }
    var pose = observation.robotPose();
    // NaN has to be caught first. Every comparison with NaN is false, so it would pass the
    // range checks below.
    if (!Double.isFinite(pose.getX())
        || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getZ())
        || !Double.isFinite(pose.getRotation().getZ())
        || !Double.isFinite(observation.timestampSeconds())
        || !Double.isFinite(observation.averageTagDistanceMeters())) {
      return Verdict.NOT_A_NUMBER;
    }
    if (observation.averageTagDistanceMeters() <= 0.0) {
      return Verdict.NO_DISTANCE;
    }
    // One tag can be solved two ways that look almost the same. Several tags can't. PhotonVision
    // uses -1 for an ambiguity that isn't valid.
    if (observation.tagCount() == 1
        && !(observation.ambiguity() >= 0.0 && observation.ambiguity() <= MAX_AMBIGUITY)) {
      return Verdict.AMBIGUOUS;
    }
    if (Math.abs(pose.getZ()) > MAX_HEIGHT_ERROR_METERS) {
      return Verdict.OFF_THE_FLOOR;
    }
    if (pose.getX() < 0.0
        || pose.getX() > fieldLengthMeters
        || pose.getY() < 0.0
        || pose.getY() > fieldWidthMeters) {
      return Verdict.OFF_THE_FIELD;
    }
    return Verdict.ACCEPTED;
  }

  /** Standard deviations for x, y and heading. Bigger means less trust. */
  static Matrix<N3, N1> stdDevs(PoseObservation observation) {
    double distance = observation.averageTagDistanceMeters();
    double scale = distance * distance / observation.tagCount();
    // One tag gives a shaky heading. Infinity makes the estimator keep the gyro's.
    double heading =
        observation.tagCount() > 1 ? HEADING_STD_DEV * scale : Double.POSITIVE_INFINITY;
    return VecBuilder.fill(XY_STD_DEV * scale, XY_STD_DEV * scale, heading);
  }
}

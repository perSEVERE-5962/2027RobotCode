package first.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.robot.subsystems.vision.VisionFilter.Verdict;
import first.robot.subsystems.vision.io.VisionIO.PoseObservation;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

class VisionFilterTest {
  private static final double FIELD_LENGTH = 16.0;
  private static final double FIELD_WIDTH = 8.0;

  private static PoseObservation at(double x, double y, double z, double ambiguity, int tags) {
    return new PoseObservation(1.0, new Pose3d(x, y, z, Rotation3d.ZERO), ambiguity, tags, 2.0);
  }

  private static Verdict check(PoseObservation observation) {
    return VisionFilter.check(observation, FIELD_LENGTH, FIELD_WIDTH);
  }

  @Test
  void goodPoseIsAccepted() {
    assertEquals(Verdict.ACCEPTED, check(at(3, 4, 0.02, 0.1, 1)));
    assertEquals(Verdict.ACCEPTED, check(at(3, 4, 0.02, 0.0, 3)));
  }

  @Test
  void noTagsIsRejected() {
    assertEquals(Verdict.NO_TAGS, check(at(3, 4, 0, 0.0, 0)));
  }

  @Test
  void oneAmbiguousTagIsRejected() {
    assertEquals(Verdict.ACCEPTED, check(at(3, 4, 0, VisionFilter.MAX_AMBIGUITY, 1)));
    assertEquals(Verdict.AMBIGUOUS, check(at(3, 4, 0, VisionFilter.MAX_AMBIGUITY + 0.01, 1)));
    assertEquals(Verdict.AMBIGUOUS, check(at(3, 4, 0, Double.NaN, 1)));
  }

  @Test
  void ambiguityIsIgnoredWithMoreThanOneTag() {
    assertEquals(Verdict.ACCEPTED, check(at(3, 4, 0, 0.9, 2)));
  }

  @Test
  void tagWithNoPoseIsRejected() {
    assertEquals(Verdict.AMBIGUOUS, check(at(3, 4, 0, -1.0, 1)));
  }

  @Test
  void zeroDistanceIsRejected() {
    assertEquals(Verdict.NO_DISTANCE, check(seen(2, 0.0)));
    assertEquals(Verdict.NO_DISTANCE, check(seen(2, -1.0)));
  }

  @Test
  void poseOffTheFloorIsRejected() {
    assertEquals(Verdict.OFF_THE_FLOOR, check(at(3, 4, 0.8, 0.0, 2)));
    assertEquals(Verdict.OFF_THE_FLOOR, check(at(3, 4, -0.8, 0.0, 2)));
  }

  @Test
  void poseOffTheFieldIsRejected() {
    assertEquals(Verdict.OFF_THE_FIELD, check(at(-0.1, 4, 0, 0.0, 2)));
    assertEquals(Verdict.OFF_THE_FIELD, check(at(FIELD_LENGTH + 0.1, 4, 0, 0.0, 2)));
    assertEquals(Verdict.OFF_THE_FIELD, check(at(3, -0.1, 0, 0.0, 2)));
    assertEquals(Verdict.OFF_THE_FIELD, check(at(3, FIELD_WIDTH + 0.1, 0, 0.0, 2)));
  }

  private static PoseObservation seen(int tags, double distanceMeters) {
    return new PoseObservation(
        1.0, new Pose3d(3, 4, 0, Rotation3d.ZERO), 0.0, tags, distanceMeters);
  }

  @Test
  void oneTagIsNotTrustedForHeading() {
    assertEquals(Double.POSITIVE_INFINITY, VisionFilter.stdDevs(seen(1, 1.0)).get(2, 0));
  }

  @Test
  void fartherTagsAreTrustedLess() {
    // Three times as far is nine times the standard deviation.
    var stdDevs = VisionFilter.stdDevs(seen(1, 3.0));

    assertEquals(9 * VisionFilter.XY_STD_DEV, stdDevs.get(0, 0), 1e-12);
    assertEquals(9 * VisionFilter.XY_STD_DEV, stdDevs.get(1, 0), 1e-12);
  }

  @Test
  void moreTagsAreTrustedMore() {
    var stdDevs = VisionFilter.stdDevs(seen(2, 2.0));

    assertEquals(2 * VisionFilter.XY_STD_DEV, stdDevs.get(0, 0), 1e-12);
    assertEquals(2 * VisionFilter.HEADING_STD_DEV, stdDevs.get(2, 0), 1e-12);
  }

  @Test
  void notANumberIsRejected() {
    assertEquals(Verdict.NOT_A_NUMBER, check(at(Double.NaN, 4, 0, 0.0, 2)));
    assertEquals(Verdict.NOT_A_NUMBER, check(at(3, Double.POSITIVE_INFINITY, 0, 0.0, 2)));
    assertEquals(Verdict.NOT_A_NUMBER, check(at(3, 4, Double.NaN, 0.0, 2)));
    assertEquals(
        Verdict.NOT_A_NUMBER,
        check(new PoseObservation(Double.NaN, new Pose3d(3, 4, 0, Rotation3d.ZERO), 0.0, 2, 2.0)));
    assertEquals(Verdict.NOT_A_NUMBER, check(seen(2, Double.NaN)));
  }
}

package first.robot.subsystems.vision.io;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.config.RobotConfig.CameraConfig;
import first.robot.subsystems.vision.Vision;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.simulation.SimHooks;

class VisionIOPhotonVisionTest {
  private static final double LOOP_SECONDS = 0.02;
  // Not zero, so a wrong robot-to-camera conversion shows up as a pose that's off by this much.
  private static final Transform3d ROBOT_TO_CAMERA =
      new Transform3d(0.3, 0.0, 0.5, Rotation3d.ZERO);
  private static int cameraNumber;

  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
  private VisionSystemSim fieldSim;
  private VisionIOPhotonVision io;

  @BeforeEach
  void pauseClock() {
    assertTrue(HAL.initialize());
    SimHooks.pauseTiming();
  }

  private void start(Field field) {
    // A new name each test. PhotonLib keeps a camera's NetworkTables topics by name.
    var config = new CameraConfig("testcam" + cameraNumber++, ROBOT_TO_CAMERA);
    var camera = new PhotonCamera(config.name());
    var cameraSim = new PhotonCameraSim(camera, SimCameraProperties.PERFECT_90DEG(), field);
    cameraSim.enableRawStream(false);
    cameraSim.enableProcessedStream(false);
    fieldSim = new VisionSystemSim("test");
    fieldSim.addAprilTags(field);
    fieldSim.addCamera(cameraSim, ROBOT_TO_CAMERA);
    io = new VisionIOPhotonVision(camera, config, field);
  }

  @AfterEach
  void resumeClock() {
    SimHooks.resumeTiming();
  }

  /** Two meters out from a tag, turned 10 degrees from facing it straight on. */
  private static Pose2d inFrontOfTag(int id) {
    var tag = Vision.FIELD.getTagPose(id).orElseThrow().toPose2d();
    var spot = tag.getTranslation().plus(new Translation2d(2.0, tag.getRotation()));
    return new Pose2d(spot, tag.getRotation().plus(Rotation2d.fromDegrees(170)));
  }

  private boolean lookFrom(Pose2d robotPose) {
    for (int i = 0; i < 20; i++) {
      fieldSim.update(robotPose);
      io.updateInputs(inputs);
      SimHooks.stepTiming(LOOP_SECONDS);
      if (inputs.poseObservations.length > 0) {
        return true;
      }
    }
    return false;
  }

  @Test
  void severalTagsInViewGiveTheRobotsPose() {
    start(Vision.FIELD);
    int tagId = Vision.FIELD.getTags().get(0).getID();
    var robot = inFrontOfTag(tagId);

    assertTrue(lookFrom(robot), "no pose in 20 loops");

    var observation = inputs.poseObservations[0];
    assertTrue(inputs.connected);
    assertEquals(robot.getX(), observation.robotPose().getX(), 0.05);
    assertEquals(robot.getY(), observation.robotPose().getY(), 0.05);
    assertEquals(0.0, observation.robotPose().getZ(), 0.05);
    assertEquals(
        0.0,
        observation.robotPose().toPose2d().getRotation().minus(robot.getRotation()).getRadians(),
        0.05);
    assertTrue(observation.tagCount() > 1, "expected a multi-tag solve");
    // The same number worked out from the field map: lens to each tag in view, averaged.
    var lens = new Pose3d(robot).transformBy(ROBOT_TO_CAMERA).getTranslation();
    double expectedDistance =
        Arrays.stream(inputs.tagIds)
            .mapToDouble(
                id -> Vision.FIELD.getTagPose(id).orElseThrow().getTranslation().getDistance(lens))
            .average()
            .orElseThrow();
    assertEquals(expectedDistance, observation.averageTagDistanceMeters(), 0.05);
    assertTrue(
        Arrays.stream(inputs.tagIds).anyMatch(id -> id == tagId),
        "tag " + tagId + " should be listed");
  }

  @Test
  void oneTagInViewGivesTheRobotsPose() {
    var onlyTag = Vision.FIELD.getTags().get(0);
    start(
        new Field(
            "One tag",
            "test",
            "test",
            null,
            Vision.FIELD.getFieldLength(),
            Vision.FIELD.getFieldWidth(),
            "FRC",
            List.of(onlyTag)));
    var robot = inFrontOfTag(onlyTag.getID());

    assertTrue(lookFrom(robot), "no pose in 20 loops");

    var observation = inputs.poseObservations[0];
    assertEquals(1, observation.tagCount());
    assertEquals(robot.getX(), observation.robotPose().getX(), 0.05);
    assertEquals(robot.getY(), observation.robotPose().getY(), 0.05);
    // The lens is 2.0 m back from the tag minus 0.3 m forward of the robot's center.
    assertEquals(1.7, observation.averageTagDistanceMeters(), 0.15);
  }

  @Test
  void cameraThatThrowsIsNotReadUntilRetry() {
    var config = new CameraConfig("testcam" + cameraNumber++, ROBOT_TO_CAMERA);
    int[] reads = new int[1];
    var camera =
        new PhotonCamera(config.name()) {
          @Override
          public List<PhotonPipelineResult> getAllUnreadResults() {
            if (reads[0]++ == 0) {
              throw new UnsupportedOperationException("wrong PhotonVision version");
            }
            return List.of();
          }
        };
    io = new VisionIOPhotonVision(camera, config, Vision.FIELD);
    inputs.connected = true;

    io.updateInputs(inputs);
    io.updateInputs(inputs);

    assertFalse(inputs.connected);
    assertEquals(0, inputs.poseObservations.length);
    assertEquals(1, reads[0], "read again right after it threw");

    SimHooks.stepTiming(VisionIOPhotonVision.RETRY_SECONDS + 1.0);
    io.updateInputs(inputs);

    assertEquals(2, reads[0], "never tried again");
  }

  @Test
  void averageDistanceOnlyCountsTagsTheSolveUsed() {
    var targets = List.of(target(1, 4.0), target(2, 4.0), target(9, 1.0));
    assertEquals(
        4.0, VisionIOPhotonVision.averageDistance(targets, List.of((short) 1, (short) 2)), 1e-9);
    assertEquals(0.0, VisionIOPhotonVision.averageDistance(targets, List.of()), 1e-9);
  }

  // PhotonLib wants four corners on every target.
  private static final List<TargetCorner> CORNERS =
      List.of(
          new TargetCorner(0, 0),
          new TargetCorner(1, 0),
          new TargetCorner(1, 1),
          new TargetCorner(0, 1));

  private static PhotonTrackedTarget target(int id, double meters) {
    var cameraToTag = new Transform3d(new Translation3d(meters, 0, 0), new Rotation3d());
    return new PhotonTrackedTarget(
        0, 0, 0, 0, id, -1, -1f, cameraToTag, cameraToTag, 0, CORNERS, CORNERS);
  }

  @Test
  void noTagInViewGivesNoPose() {
    start(Vision.FIELD);
    // Well off the field with its back to it.
    var facingAway = new Pose2d(-20, -20, Rotation2d.fromDegrees(-135));

    assertFalse(lookFrom(facingAway));
    assertTrue(inputs.connected, "seeing nothing isn't a disconnect");
  }
}

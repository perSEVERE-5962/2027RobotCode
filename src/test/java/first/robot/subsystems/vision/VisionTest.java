package first.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.FakeDriverStation;
import first.robot.RobotIdentity;
import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.io.FakeGyroIO;
import first.robot.subsystems.drive.io.FakeModuleIO;
import first.robot.subsystems.vision.VisionFilter.Verdict;
import first.robot.subsystems.vision.io.FakeVisionIO;
import first.robot.subsystems.vision.io.VisionIO.PoseObservation;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;

class VisionTest {
  private final FakeVisionIO front = new FakeVisionIO();
  private final FakeVisionIO back = new FakeVisionIO();
  private final List<Pose2d> poses = new ArrayList<>();
  private final List<Double> timestamps = new ArrayList<>();
  private final List<Double> xStdDevs = new ArrayList<>();
  private final Vision vision =
      new Vision(
          (pose, timestamp, stdDevs) -> {
            poses.add(pose);
            timestamps.add(timestamp);
            xStdDevs.add(stdDevs.get(0, 0));
          },
          front,
          back);

  private static PoseObservation seen(double timestamp, double x, double y, double headingRad) {
    return new PoseObservation(
        timestamp, new Pose3d(x, y, 0, new Rotation3d(0, 0, headingRad)), 0.0, 2, 2.0);
  }

  @Test
  void acceptedPosesGoToTheConsumer() {
    front.pending.add(seen(1.0, 3, 4, 0.5));
    back.pending.add(seen(1.01, 5, 6, 0.0));

    vision.periodic();

    assertEquals(
        List.of(new Pose2d(3, 4, new Rotation2d(0.5)), new Pose2d(5, 6, Rotation2d.ZERO)), poses);
    assertEquals(List.of(1.0, 1.01), timestamps);
    assertEquals(VisionFilter.stdDevs(seen(1.0, 3, 4, 0.5)).get(0, 0), xStdDevs.get(0));
  }

  @Test
  void posesGoToTheDriveOldestFirst() {
    front.pending.add(seen(1.04, 3, 4, 0.0));
    back.pending.add(seen(1.02, 5, 6, 0.0));

    vision.periodic();

    assertEquals(List.of(1.02, 1.04), timestamps);
  }

  @Test
  void aLatePoseStillGoesInAndGetsCounted() {
    front.pending.add(seen(1.04, 3, 4, 0.0));
    vision.periodic();
    back.pending.add(seen(1.02, 5, 6, 0.0));
    vision.periodic();

    assertEquals(List.of(1.04, 1.02), timestamps);
    assertEquals(1, vision.lateCount());
  }

  @Test
  void rejectedPosesAreDropped() {
    front.pending.add(seen(1.0, -3, 4, 0.0));
    front.pending.add(seen(1.02, 3, 4, 0.0));

    vision.periodic();

    assertEquals(List.of(new Pose2d(3, 4, Rotation2d.ZERO)), poses);
    assertEquals(1, vision.verdictCount(Verdict.ACCEPTED));
    assertEquals(1, vision.verdictCount(Verdict.OFF_THE_FIELD));
    assertEquals(0, vision.verdictCount(Verdict.AMBIGUOUS));
  }

  @Test
  void disconnectedCameraAlerts() {
    vision.periodic();
    assertFalse(Vision.CAMERA_ALERT.get());

    back.connected = false;
    vision.periodic();
    assertTrue(Vision.CAMERA_ALERT.get());

    back.connected = true;
    vision.periodic();
    assertFalse(Vision.CAMERA_ALERT.get());
  }

  // A Drive sitting still at (2, 2) while one camera reports the same pose for 100 loops.
  private static Drive driveSeeing(double x, double headingRad, int tags) {
    FakeDriverStation.enableTeleop();
    var drive =
        new Drive(
            RobotConfig.forIdentity(RobotIdentity.SIM),
            true,
            new FakeGyroIO(),
            FakeModuleIO.four(),
            Scheduler.createIndependentScheduler());
    var camera = new FakeVisionIO();
    var vision = new Vision(drive::addVisionMeasurement, camera);
    drive.setPose(new Pose2d(2, 2, Rotation2d.ZERO));
    for (int loop = 1; loop <= 100; loop++) {
      drive.periodic();
      camera.pending.add(
          new PoseObservation(
              loop * FakeModuleIO.LOOP_SECONDS,
              new Pose3d(x, 2, 0, new Rotation3d(0, 0, headingRad)),
              0.0,
              tags,
              2.0));
      vision.periodic();
    }
    return drive;
  }

  @Test
  void cameraPosesPullTheDrivePoseOver() {
    var drive = driveSeeing(2.5, 0.0, 2);

    assertEquals(2.5, drive.getPose().getX(), 0.05);
    assertEquals(2.0, drive.getPose().getY(), 0.05);
  }

  @Test
  void oneTagDoesNotChangeTheHeading() {
    var drive = driveSeeing(2.0, 1.0, 1);

    assertEquals(0.0, drive.getRotation().getRadians(), 1e-6);
  }
}

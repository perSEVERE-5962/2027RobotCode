package first.robot.subsystems.vision.io;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.subsystems.vision.io.VisionIO.PoseObservation;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

class VisionIOInputsTest {
  @Test
  void inputsSurviveALogRoundTrip() {
    var inputs = new VisionIOInputsAutoLogged();
    inputs.connected = true;
    inputs.poseObservations =
        new PoseObservation[] {
          new PoseObservation(12.5, new Pose3d(1, 2, 0, new Rotation3d(0, 0, 0.5)), 0.1, 1, 2.5),
          new PoseObservation(12.52, new Pose3d(1.1, 2, 0, new Rotation3d(0, 0, 0.6)), 0.0, 3, 4.0)
        };
    inputs.tagIds = new int[] {4, 7, 12};

    var table = new LogTable(0);
    inputs.toLog(table);
    var copy = new VisionIOInputsAutoLogged();
    copy.fromLog(table);

    assertTrue(copy.connected);
    assertArrayEquals(inputs.poseObservations, copy.poseObservations);
    assertArrayEquals(new int[] {4, 7, 12}, copy.tagIds);
  }
}

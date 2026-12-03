package first.robot.subsystems.vision.io;

import java.util.ArrayList;
import java.util.List;

/** A camera that reports whatever the test queued up, once, on the next read. */
public class FakeVisionIO implements VisionIO {
  public boolean connected = true;
  public final List<PoseObservation> pending = new ArrayList<>();

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.connected = connected;
    inputs.poseObservations = pending.toArray(PoseObservation[]::new);
    pending.clear();
  }
}

package first.robot.subsystems.vision.io;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose3d;

/** One camera that works out where the robot is from the AprilTags it sees. */
public interface VisionIO {
  /**
   * One pose from one camera frame.
   *
   * @param timestampSeconds when the frame was taken, on the robot's clock
   * @param robotPose where the robot was on the field, not where the camera was
   * @param ambiguity 0 is a sure thing and 1 is a coin flip. It only means something with one tag.
   * @param averageTagDistanceMeters from the camera to those tags
   */
  public static record PoseObservation(
      double timestampSeconds,
      Pose3d robotPose,
      double ambiguity,
      int tagCount,
      double averageTagDistanceMeters) {}

  @AutoLog
  public static class VisionIOInputs {
    public boolean connected = false;

    /** Every pose since the last loop, oldest first. */
    public PoseObservation[] poseObservations = new PoseObservation[] {};

    /** Tags in the newest frame. */
    public int[] tagIds = new int[] {};
  }

  default void updateInputs(VisionIOInputs inputs) {}
}

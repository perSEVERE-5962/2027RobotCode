package first.robot.subsystems.vision;

import first.robot.subsystems.vision.VisionFilter.Verdict;
import first.robot.subsystems.vision.io.VisionIO;
import first.robot.subsystems.vision.io.VisionIOInputsAutoLogged;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.util.Alert;

/**
 * Reads every camera, throws out the poses that can't be right, and hands the rest to whoever keeps
 * the robot's pose. It doesn't move anything, so it isn't a mechanism.
 */
public class Vision {
  /** Where accepted poses go. Drive's addVisionMeasurement fits this. */
  @FunctionalInterface
  public interface PoseConsumer {
    void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
  }

  // WPILib's default field, until the 2027 one comes out.
  public static final Field FIELD = Field.loadField(Fields.DEFAULT_FIELD);

  // Static for the same reason as Drive's alerts.
  static final Alert CAMERA_ALERT =
      new Alert(
          "vision-camera-disconnected", "A vision camera is disconnected.", Alert.Level.MEDIUM);

  private final PoseConsumer consumer;
  private final VisionIO[] cameras;
  private final VisionIOInputsAutoLogged[] inputs;
  private final String[] logKeys;
  private final List<Pose3d> accepted = new ArrayList<>();
  private final List<Pose3d> rejected = new ArrayList<>();
  private final List<VisionIO.PoseObservation> toFuse = new ArrayList<>();
  // How many poses have gotten each verdict since boot, in the order the enum lists them.
  private final int[] verdictCounts = new int[Verdict.values().length];
  private double newestSentSeconds = Double.NEGATIVE_INFINITY;
  private int lateCount;

  public Vision(PoseConsumer consumer, VisionIO... cameras) {
    this.consumer = consumer;
    this.cameras = cameras;
    inputs = new VisionIOInputsAutoLogged[cameras.length];
    logKeys = new String[cameras.length];
    for (int i = 0; i < cameras.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
      logKeys[i] = "Vision/Camera" + i;
    }
  }

  public void periodic() {
    accepted.clear();
    rejected.clear();
    toFuse.clear();
    boolean anyDisconnected = false;

    for (int i = 0; i < cameras.length; i++) {
      cameras[i].updateInputs(inputs[i]);
      Logger.processInputs(logKeys[i], inputs[i]);
      anyDisconnected |= !inputs[i].connected;

      for (var observation : inputs[i].poseObservations) {
        var verdict =
            VisionFilter.check(observation, FIELD.getFieldLength(), FIELD.getFieldWidth());
        verdictCounts[verdict.ordinal()]++;
        if (verdict == Verdict.ACCEPTED) {
          accepted.add(observation.robotPose());
          toFuse.add(observation);
        } else {
          rejected.add(observation.robotPose());
        }
      }
    }

    // The pose estimator drops every vision update newer than the one it's given, so they go in
    // oldest first. Otherwise a slower camera's older pose would wipe out a newer one.
    toFuse.sort(Comparator.comparingDouble(VisionIO.PoseObservation::timestampSeconds));
    for (var observation : toFuse) {
      // A pose older than one already sent still goes in, and the estimator drops the newer ones
      // when it does. Putting them back needs the estimator's clock and its resets, which only
      // Drive has, so this just counts how often it happens.
      if (observation.timestampSeconds() < newestSentSeconds) {
        lateCount++;
      }
      newestSentSeconds = Math.max(newestSentSeconds, observation.timestampSeconds());
      consumer.accept(
          observation.robotPose().toPose2d(),
          observation.timestampSeconds(),
          VisionFilter.stdDevs(observation));
    }

    // Both lists every loop, even when empty, so an old pose doesn't sit in the log looking new.
    Logger.recordOutput("Vision/Accepted", accepted.toArray(Pose3d[]::new));
    Logger.recordOutput("Vision/Rejected", rejected.toArray(Pose3d[]::new));
    Logger.recordOutput("Vision/VerdictCounts", verdictCounts);
    Logger.recordOutput("Vision/LateCount", lateCount);
    CAMERA_ALERT.set(anyDisconnected);
  }

  int verdictCount(Verdict verdict) {
    return verdictCounts[verdict.ordinal()];
  }

  int lateCount() {
    return lateCount;
  }
}

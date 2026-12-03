package first.robot.subsystems.vision.io;

import first.robot.config.RobotConfig.CameraConfig;
import java.util.ArrayList;
import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.Timer;

/**
 * A camera running PhotonVision. When it sees two or more tags, PhotonVision solves one pose from
 * all of them on the coprocessor. With one tag we work the pose out here from where that tag is on
 * the field.
 */
public class VisionIOPhotonVision implements VisionIO {
  // How long the camera is left alone after a read throws.
  static final double RETRY_SECONDS = 10.0;

  private final PhotonCamera camera;
  private final Transform3d cameraToRobot;
  private final Field field;
  private double retryAtSeconds;
  private boolean reportedReadError;

  public VisionIOPhotonVision(CameraConfig config, Field field) {
    this(new PhotonCamera(config.name()), config, field);
  }

  // Tests make the camera themselves so they can put a simulated one behind it.
  VisionIOPhotonVision(PhotonCamera camera, CameraConfig config, Field field) {
    this.camera = camera;
    this.cameraToRobot = config.robotToCamera().inverse();
    this.field = field;
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    List<PhotonPipelineResult> results = null;
    if (Timer.getTimestamp() >= retryAtSeconds) {
      try {
        results = camera.getAllUnreadResults();
      } catch (RuntimeException e) {
        // PhotonLib throws here when the coprocessor runs a different PhotonVision version. It
        // only checks once every 5 seconds and hands back unchecked results in between, so the
        // camera is left alone for longer than that.
        retryAtSeconds = Timer.getTimestamp() + RETRY_SECONDS;
        if (!reportedReadError) {
          reportedReadError = true;
          DriverStationErrors.reportError(
              "Camera " + camera.getName() + " can't be read: " + e.getMessage(), false);
        }
      }
    }
    if (results == null) {
      inputs.connected = false;
      inputs.poseObservations = new PoseObservation[0];
      return;
    }
    inputs.connected = camera.isConnected();

    var observations = new ArrayList<PoseObservation>(results.size());
    for (var result : results) {
      var multiTag = result.getMultiTagResult();
      if (multiTag.isPresent()) {
        var usedIds = multiTag.get().fiducialIDsUsed;
        observations.add(
            new PoseObservation(
                result.getTimestampSeconds(),
                // The solve gives where the camera is on the field.
                Pose3d.ZERO.plus(multiTag.get().estimatedPose.best).plus(cameraToRobot),
                multiTag.get().estimatedPose.ambiguity,
                usedIds.size(),
                averageDistance(result.getTargets(), usedIds)));
      } else if (result.hasTargets()) {
        var target = result.getBestTarget();
        var tagPose = field.getTagPose(target.getFiducialId());
        if (tagPose.isPresent()) {
          var cameraToTag = target.getBestCameraToTarget();
          observations.add(
              new PoseObservation(
                  result.getTimestampSeconds(),
                  tagPose.get().plus(cameraToTag.inverse()).plus(cameraToRobot),
                  target.getPoseAmbiguity(),
                  1,
                  cameraToTag.getTranslation().getNorm()));
        }
      }
    }
    inputs.poseObservations = observations.toArray(PoseObservation[]::new);

    // A camera slower than the robot loop has loops with no new frame. The tag list is only
    // replaced when there is one, so it doesn't blink empty in between.
    if (!results.isEmpty()) {
      var targets = results.get(results.size() - 1).getTargets();
      inputs.tagIds = new int[targets.size()];
      for (int i = 0; i < inputs.tagIds.length; i++) {
        inputs.tagIds[i] = targets.get(i).getFiducialId();
      }
    }
  }

  // Only the tags the multi-tag solve used. The target list can also have tags the solve skipped,
  // and a close one would make the pose look more trustworthy than it is. 0 gets the pose thrown
  // out by the filter.
  static double averageDistance(List<PhotonTrackedTarget> targets, List<Short> usedIds) {
    double total = 0.0;
    int count = 0;
    for (var target : targets) {
      if (usedIds.contains((short) target.getFiducialId())) {
        total += target.getBestCameraToTarget().getTranslation().getNorm();
        count++;
      }
    }
    return count == 0 ? 0.0 : total / count;
  }
}

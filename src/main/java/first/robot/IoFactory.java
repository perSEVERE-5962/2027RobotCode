package first.robot;

import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.io.GyroIO;
import first.robot.subsystems.drive.io.ModuleIO;
import first.robot.subsystems.drive.io.ModuleIOSpark;
import first.robot.subsystems.drive.io.ModuleIOSparkSim;
import first.robot.subsystems.vision.io.VisionIO;

/**
 * Picks the IO classes for the mode and robot we're on. Nothing else should check either one. In
 * replay every IO is empty, because the inputs come from the log.
 */
public final class IoFactory {
  private IoFactory() {}

  public record DriveIO(boolean gyroInstalled, GyroIO gyro, ModuleIO[] modules) {}

  public static VisionIO[] vision(Constants.Mode mode, RobotConfig config) {
    var cameras = new VisionIO[config.cameras().size()];
    for (int i = 0; i < cameras.length; i++) {
      // Every camera reads nothing until the PhotonVision IO exists (#56). Replay keeps this one.
      cameras[i] = new VisionIO() {};
    }
    return cameras;
  }

  public static DriveIO drive(Constants.Mode mode, RobotIdentity identity, RobotConfig config) {
    var drive = config.drive();
    var modules = new ModuleIO[drive.modules().size()];
    for (int i = 0; i < modules.length; i++) {
      var module = drive.modules().get(i);
      if (mode == Constants.Mode.REAL && identity == RobotIdentity.PRACTICE_BOT) {
        modules[i] = new ModuleIOSpark(module, drive.driveGearRatio());
      } else if (mode == Constants.Mode.SIM) {
        // Sim runs R2's SPARK code on simulated motors. A plain ModuleIOSim is #22.
        modules[i] = new ModuleIOSparkSim(module, drive.driveGearRatio(), drive.turnGearRatio());
      } else {
        // Replay, and the comp bot until ModuleIOTalonFX exists (#21).
        modules[i] = new ModuleIO() {};
      }
    }
    // Sim has no gyro, so its heading comes from the wheels.
    // REAL gets the Pigeon 2 IO once it exists (#23).
    // Replaying a sim log raises the gyro alert. Replay can't tell the log came from sim until
    // the robot identity gets read from the log (#77).
    return new DriveIO(mode != Constants.Mode.SIM, new GyroIO() {}, modules);
  }
}

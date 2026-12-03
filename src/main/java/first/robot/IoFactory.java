package first.robot;

import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.io.GyroIO;
import first.robot.subsystems.drive.io.ModuleIO;
import first.robot.subsystems.drive.io.ModuleIOSpark;

/**
 * Picks the IO classes for the mode and robot we're on. Nothing else should check either one. In
 * replay every IO is empty, because the inputs come from the log.
 */
public final class IoFactory {
  private IoFactory() {}

  public record DriveIO(boolean gyroInstalled, GyroIO gyro, ModuleIO[] modules) {}

  public static DriveIO drive(Constants.Mode mode, RobotIdentity identity, RobotConfig config) {
    var moduleConfigs = config.drive().modules();
    var modules = new ModuleIO[moduleConfigs.size()];
    for (int i = 0; i < modules.length; i++) {
      if (mode == Constants.Mode.REAL && identity == RobotIdentity.PRACTICE_BOT) {
        modules[i] = new ModuleIOSpark(moduleConfigs.get(i), config.drive().driveGearRatio());
      } else {
        // The rest get a module that does nothing until theirs is merged. That's ModuleIOSim for
        // sim (#22) and ModuleIOTalonFX for the comp bot (#21). Replay keeps this one.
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

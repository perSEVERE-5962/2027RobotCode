package first.robot;

import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.io.GyroIO;
import first.robot.subsystems.drive.io.GyroIOPigeon2;
import first.robot.subsystems.drive.io.ModuleIO;
import first.robot.subsystems.drive.io.ModuleIOSpark;
import first.robot.subsystems.drive.io.ModuleIOTalonFX;
import first.robot.subsystems.drive.io.ModuleIOTalonFXSim;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.io.VisionIO;
import first.robot.subsystems.vision.io.VisionIOPhotonVision;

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
      cameras[i] =
          switch (mode) {
            case REAL -> new VisionIOPhotonVision(config.cameras().get(i), Vision.FIELD);
            // PhotonLib can simulate a camera, but it has to be told where the robot really is,
            // and sim doesn't track that.
            case SIM -> new BlindCamera();
            case REPLAY -> new VisionIO() {};
          };
    }
    return cameras;
  }

  /** A sim camera: plugged in, so it doesn't alert, but it never sees a tag. */
  private static final class BlindCamera implements VisionIO {
    @Override
    public void updateInputs(VisionIOInputs inputs) {
      inputs.connected = true;
    }
  }

  public static DriveIO drive(Constants.Mode mode, RobotIdentity identity, RobotConfig config) {
    var drive = config.drive();
    var modules = new ModuleIO[drive.modules().size()];
    for (int i = 0; i < modules.length; i++) {
      var module = drive.modules().get(i);
      modules[i] =
          switch (mode) {
            case REAL ->
                identity == RobotIdentity.PRACTICE_BOT
                    ? new ModuleIOSpark(module, drive.driveGearRatio())
                    : new ModuleIOTalonFX(module, drive.driveGearRatio());
            // Sim runs the real Talon code on CTRE's simulated devices, like ModuleIOSparkSim does
            // for the SPARKs in the tests. A plain ModuleIOSim is #22.
            case SIM ->
                new ModuleIOTalonFXSim(module, drive.driveGearRatio(), drive.turnGearRatio());
            case REPLAY -> new ModuleIO() {};
          };
    }
    // Sim has no gyro, so its heading comes from the wheels.
    // Replaying a sim log raises the gyro alert. Replay can't tell the log came from sim until
    // the robot identity gets read from the log (#77).
    GyroIO gyro =
        mode == Constants.Mode.REAL
            ? new GyroIOPigeon2(drive.gyroBusId(), drive.gyroCanId())
            : new GyroIO() {};
    return new DriveIO(mode != Constants.Mode.SIM, gyro, modules);
  }
}

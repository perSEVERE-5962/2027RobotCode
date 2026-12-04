package first.robot;

import java.nio.file.Files;
import java.nio.file.Path;

/**
 * The board the code is running on. A Raspberry Pi 5 can run the SystemCore image, but only can_s0
 * and can_s1 are real buses on it, and nothing on it sends the heartbeat that lets motors enable.
 */
public enum Controller {
  SYSTEMCORE,
  PI_5;

  private static final Path MODEL = Path.of("/proc/device-tree/model");

  /** Sim and replay always get SYSTEMCORE. */
  public static Controller detect(Constants.Mode mode) {
    return mode == Constants.Mode.REAL ? detect(MODEL) : SYSTEMCORE;
  }

  // Split out so tests can hand in their own model file.
  static Controller detect(Path model) {
    try {
      return fromModel(Files.readString(model));
    } catch (Exception e) {
      return SYSTEMCORE;
    }
  }

  // Anything that isn't a Pi 5, including a file we couldn't read, counts as a SystemCore. Being
  // wrong that way means no heartbeat at all, never a second one on a real SystemCore.
  static Controller fromModel(String model) {
    return model.startsWith("Raspberry Pi 5 Model B") ? PI_5 : SYSTEMCORE;
  }
}

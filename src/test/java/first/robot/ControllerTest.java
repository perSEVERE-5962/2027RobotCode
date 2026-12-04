package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class ControllerTest {
  @TempDir Path tempDir;

  @Test
  void piFiveModelIsAPi() {
    assertEquals(Controller.PI_5, Controller.fromModel("Raspberry Pi 5 Model B Rev 1.1\0"));
  }

  @Test
  void otherBoardsCountAsSystemCore() {
    assertEquals(
        Controller.SYSTEMCORE, Controller.fromModel("Raspberry Pi Compute Module 5 Rev 1.0\0"));
    assertEquals(Controller.SYSTEMCORE, Controller.fromModel(""));
  }

  @Test
  void readsTheModelFile() throws IOException {
    Path model = tempDir.resolve("model");
    Files.writeString(model, "Raspberry Pi 5 Model B Rev 1.1\0");
    assertEquals(Controller.PI_5, Controller.detect(model));
  }

  @Test
  void missingModelFileCountsAsSystemCore() {
    assertEquals(Controller.SYSTEMCORE, Controller.detect(tempDir.resolve("model")));
  }

  @Test
  void simAndReplayNeverLookForAPi() {
    assertEquals(Controller.SYSTEMCORE, Controller.detect(Constants.Mode.SIM));
    assertEquals(Controller.SYSTEMCORE, Controller.detect(Constants.Mode.REPLAY));
  }
}

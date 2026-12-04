package first.robot;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.simulation.DriverStationSim;

class PiHeartbeatTest {
  private final List<byte[]> frames = new ArrayList<>();
  private final List<Integer> buses = new ArrayList<>();
  private int status;
  private final PiHeartbeat heartbeat =
      new PiHeartbeat(
          0,
          (bus, data) -> {
            buses.add(bus);
            frames.add(data.clone());
            return status;
          });

  @AfterEach
  void disable() {
    DriverStationSim.setEStop(false);
    FakeDriverStation.disable();
  }

  @Test
  void disabledFrameIsAllZeros() {
    FakeDriverStation.selectUtility();
    heartbeat.send();
    assertArrayEquals(new byte[8], frames.get(0));
  }

  @Test
  void teleopSetsTheWatchdogAndEnabledBits() {
    FakeDriverStation.enableTeleop();
    heartbeat.send();

    var expected = new byte[8];
    expected[4] = 0x12;
    assertArrayEquals(expected, frames.get(0));
  }

  @Test
  void autoAndUtilityAddTheirModeBits() {
    FakeDriverStation.enableAuto();
    heartbeat.send();
    FakeDriverStation.enableUtility();
    heartbeat.send();

    assertEquals(0x16, frames.get(0)[4]);
    assertEquals(0x1A, frames.get(1)[4]);
  }

  @Test
  void eStopClearsTheBitsWhileStillEnabled() {
    FakeDriverStation.enableTeleop();
    DriverStationSim.setEStop(true);
    FakeDriverStation.send();
    heartbeat.send();
    assertEquals(0, frames.get(0)[4]);
  }

  @Test
  void disablingClearsTheBitsOnTheNextFrame() {
    FakeDriverStation.enableTeleop();
    heartbeat.send();
    FakeDriverStation.disable();
    heartbeat.send();

    assertEquals(0x12, frames.get(0)[4]);
    assertEquals(0, frames.get(1)[4]);
  }

  @Test
  void oneFramePerCallOnItsOwnBus() {
    var onBus3 =
        new PiHeartbeat(
            3,
            (bus, data) -> {
              buses.add(bus);
              return 0;
            });
    onBus3.send();
    onBus3.send();
    assertEquals(List.of(3, 3), buses);
  }

  @Test
  void failedSendAlertsUntilOneGoesOut() {
    status = -1;
    heartbeat.send();
    assertTrue(PiHeartbeat.SEND_ALERT.get());

    var throwing =
        new PiHeartbeat(
            0,
            (bus, data) -> {
              throw new IllegalStateException("bus gone");
            });
    throwing.send();
    assertTrue(PiHeartbeat.SEND_ALERT.get());

    status = 0;
    heartbeat.send();
    assertFalse(PiHeartbeat.SEND_ALERT.get());
  }
}

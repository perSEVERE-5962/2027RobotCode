package first.robot;

import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.can.CANJNI;
import org.wpilib.util.Alert;

/**
 * Sends the FRC heartbeat on a Pi 5, where nothing else does. Motor controllers only run while
 * they're getting it.
 *
 * <p>The frame is the Universal Heartbeat on WPILib's CAN addressing page: id 0x01011840, 8 bytes,
 * every 20 ms. Motor controllers enable while its system watchdog bit is set, and act disabled once
 * 100 ms go by without a frame. Only the mode bits get filled in here.
 */
public final class PiHeartbeat {
  static final int FRAME_ID = 0x01011840;

  // Bits in data[4]. The WPILib page calls it byte 5 because it counts from 1.
  static final int ENABLED = 0x02;
  static final int AUTONOMOUS = 0x04;
  static final int TEST = 0x08;
  static final int WATCHDOG = 0x10;

  static final Alert SEND_ALERT =
      new Alert(
          "pi-heartbeat-failed",
          "Pi heartbeat didn't go out, so the motors can't enable.",
          Alert.Level.HIGH);

  /** Puts one frame on a bus and returns 0 if it went out. Tests catch the frames instead. */
  interface Sender {
    int send(int busId, byte[] data);
  }

  private final int busId;
  private final Sender sender;
  private final byte[] data = new byte[8];

  PiHeartbeat(int busId, Sender sender) {
    this.busId = busId;
    this.sender = sender;
  }

  public static PiHeartbeat onBus(int busId) {
    // One frame per call, never a repeating one. HAL would keep resending a repeating frame after
    // the robot loop stopped, and the motors would stay enabled.
    return new PiHeartbeat(
        busId,
        (bus, frame) ->
            CANJNI.sendMessage(
                bus, FRAME_ID, frame, frame.length, 0, CANJNI.CAN_SEND_PERIOD_NO_REPEAT));
  }

  /** Call it every robot loop, disabled too. Each frame has the Driver Station's mode right now. */
  public void send() {
    int bits = modeBits();
    data[4] = (byte) bits;
    int status;
    try {
      status = sender.send(busId, data);
    } catch (RuntimeException e) {
      status = -1;
    }
    SEND_ALERT.set(status != 0);
    Logger.recordOutput("PiHeartbeat/ModeBits", bits);
  }

  static int modeBits() {
    if (!RobotState.isEnabled() || RobotState.isEStopped()) {
      return 0;
    }
    int bits = WATCHDOG | ENABLED;
    if (RobotState.isAutonomous()) {
      bits |= AUTONOMOUS;
    }
    if (RobotState.isUtility()) {
      bits |= TEST;
    }
    return bits;
  }
}

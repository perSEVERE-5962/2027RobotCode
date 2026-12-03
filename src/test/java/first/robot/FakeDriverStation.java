package first.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

/**
 * The scheduler won't start a mechanism's command while the robot is disabled, so command tests
 * enable it here first.
 */
public final class FakeDriverStation {
  private FakeDriverStation() {}

  public static void enableTeleop() {
    set(RobotMode.TELEOPERATED, true);
  }

  public static void enableAuto() {
    set(RobotMode.AUTONOMOUS, true);
  }

  /** Disables without changing the selected mode, like hitting Disable on the real DS. */
  public static void disable() {
    DriverStationSim.setEnabled(false);
    send();
  }

  private static void set(RobotMode mode, boolean enabled) {
    assertTrue(HAL.initialize());
    // The robot base class makes this call on a real robot. DriverStationBackend.getOpMode()
    // returns "" until it's made.
    DriverStationBackend.observeUserProgramStarting();
    DriverStationSim.setOpMode(0);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setEnabled(enabled);
    send();
  }

  private static void send() {
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }
}

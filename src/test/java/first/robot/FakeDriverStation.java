package first.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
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

  /**
   * Picks an entry from the robot's opmode list the way the real DS does, by the mode plus a hash
   * of the name. The robot has to have published its list first.
   */
  public static void pick(RobotMode mode, String opMode, boolean enabled) {
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setOpMode(OpModeOption.makeId(mode, opMode.hashCode()));
    DriverStationSim.setEnabled(enabled);
    send();
  }

  public static void enableUtility() {
    set(RobotMode.UTILITY, true);
  }

  /** Not enabled, so the wheels can be turned by hand. */
  public static void selectUtility() {
    set(RobotMode.UTILITY, false);
  }

  /** Disables without changing the selected mode, like hitting Disable on the real DS. */
  public static void disable() {
    DriverStationSim.setEnabled(false);
    send();
  }

  public static void setAlliance(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    send();
  }

  /** Makes the robot side see what a test just set on the DS or on a simulated controller. */
  public static void send() {
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  private static void set(RobotMode mode, boolean enabled) {
    assertTrue(HAL.initialize());
    // The robot base class makes this call on a real robot. DriverStationBackend.getOpMode()
    // returns "" until it's made.
    DriverStationBackend.observeUserProgramStarting();
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.setOpMode(0);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setEnabled(enabled);
    send();
  }
}

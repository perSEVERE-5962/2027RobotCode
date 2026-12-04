package first.robot;

import org.wpilib.framework.RobotBase;

/**
 * The runtime mode AdvantageKit uses. It's always REAL on the robot. Off the robot, simMode picks
 * between SIM (physics sim) and REPLAY (replaying a log file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}

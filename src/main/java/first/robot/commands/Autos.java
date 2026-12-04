package first.robot.commands;

import first.robot.config.RobotConfig.SpeedCaps;
import first.robot.subsystems.drive.Drive;
import java.util.LinkedHashMap;
import java.util.Map;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;

/** The autos, and the list the Driver Station shows for picking one. */
public final class Autos {
  public static final String DO_NOTHING = "Do Nothing";
  public static final String DRIVE_FORWARD = "Drive Forward";
  public static final String TELEOP = "Teleop";
  public static final String BRING_UP = "Bring-up";

  private final Map<String, Command> routines = new LinkedHashMap<>();

  public Autos(Drive drive, SpeedCaps caps) {
    routines.put(DO_NOTHING, Command.noRequirements(coroutine -> {}).named(DO_NOTHING));
    routines.put(
        DRIVE_FORWARD,
        DriveToPose.create(
            drive,
            caps,
            () -> drive.getPose().plus(new Transform2d(1.0, 0.0, Rotation2d.ZERO)),
            5.0)); // seconds before it gives up
  }

  /** Teleop and utility get an entry too, so there's something to pick in every mode. */
  public void publish() {
    // Start from an empty list. Adding the same name twice throws, and tests build more than one
    // robot.
    RobotState.clearOpModes();
    for (String name : routines.keySet()) {
      RobotState.addOpMode(RobotMode.AUTONOMOUS, name);
    }
    RobotState.addOpMode(RobotMode.TELEOPERATED, TELEOP);
    RobotState.addOpMode(RobotMode.UTILITY, BRING_UP);
    RobotState.publishOpModes();
  }

  /** The auto picked on the Driver Station, or Do Nothing if the pick isn't one of ours. */
  public Command selected() {
    return routines.getOrDefault(RobotState.getOpMode(), routines.get(DO_NOTHING));
  }
}

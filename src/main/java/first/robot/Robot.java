package first.robot;

import first.robot.config.RobotConfig;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

public class Robot extends LoggedRobot {
  private final RobotContainer container;
  // Null unless this is a Pi 5. A real SystemCore sends its own heartbeat.
  private final PiHeartbeat heartbeat;

  public Robot() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
          case 0 -> "All changes committed";
          case 1 -> "Uncommitted changes";
          default -> "Unknown";
        });

    // Resolve before Logger.start so the identity lands in the log metadata
    RobotIdentity identity = RobotIdentity.resolve(Constants.currentMode);
    Logger.recordMetadata("RobotIdentity", identity.toString());
    Controller controller = Controller.detect(Constants.currentMode);
    Logger.recordMetadata("Controller", controller.toString());

    switch (Constants.currentMode) {
      case REAL:
        // Use SystemCore's home folder. The default /U/logs path is for roboRIO USB drives.
        Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs"));
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case SIM:
        // Log to a file too, so a sim run leaves something to replay.
        Logger.addDataReceiver(new WPILOGWriter("logs"));
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    Logger.start();

    var config = RobotConfig.forIdentity(identity, controller);
    container = new RobotContainer(Constants.currentMode, identity, config);
    // The drive is the only thing with motors so far, so its bus is the only one that needs this.
    heartbeat =
        controller == Controller.PI_5
            ? PiHeartbeat.onBus(config.drive().modules().get(0).busId())
            : null;
  }

  @Override
  public void robotPeriodic() {
    if (heartbeat != null) {
      heartbeat.send();
    }
    container.periodic();
    Logger.recordOutput("Scheduler/Faults", container.schedulerFaults());
    Logger.recordOutput("Scheduler/LastFault", container.lastSchedulerFault());
  }

  @Override
  public void autonomousInit() {}

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {}

  @Override
  public void teleopPeriodic() {}

  @Override
  public void utilityInit() {}

  @Override
  public void utilityPeriodic() {}
}

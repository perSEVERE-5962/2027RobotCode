package first.robot;

import first.robot.commands.Autos;
import first.robot.commands.FeedforwardCharacterization;
import first.robot.commands.TeleopDrive;
import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.io.VisionIO;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.util.Alert;

/** Owns the robot's scheduler, its mechanisms and the driver's controls. */
public class RobotContainer {
  private static final int DRIVER_PORT = 0;
  static final double STEER_CHECK_VOLTS = 1.0;

  static final Alert CONTROLLER_ALERT =
      new Alert(
          "driver-controller-disconnected",
          "Driver controller disconnected (port " + DRIVER_PORT + ").",
          Alert.Level.HIGH);

  // Nothing in this repo runs Scheduler.getDefault(), so anything bound to it never fires.
  // Triggers, controllers and mechanisms all use the default unless they're handed this one, and
  // RobotModeTriggers always does.
  private final Scheduler scheduler = Scheduler.createIndependentScheduler();

  private final Drive drive;
  private final Vision vision;
  private final CommandXboxController driver = new CommandXboxController(scheduler, DRIVER_PORT);
  private final Command teleopDrive;
  private final Command lockWheels;
  private final Command zeroHeading;
  private final Command printWheelOffsets;
  private final Command characterizeFeedforward;
  private final Command steerCheck;
  private final Command runPickedAuto;
  private final Trigger autoEnabled = new Trigger(scheduler, RobotState::isAutonomousEnabled);

  // The DS mode and opmode the bindings were last set up for.
  private RobotMode boundMode = RobotMode.UNKNOWN;
  private long boundOpMode;

  private int schedulerFaults;
  private String lastSchedulerFault = "";

  public RobotContainer(Constants.Mode mode, RobotIdentity identity) {
    this(mode, identity, RobotConfig.forIdentity(identity));
  }

  private RobotContainer(Constants.Mode mode, RobotIdentity identity, RobotConfig config) {
    this(config, IoFactory.drive(mode, identity, config), IoFactory.vision(mode, config));
  }

  // Tests use this one to hand in their own IO.
  RobotContainer(RobotConfig config, IoFactory.DriveIO driveIO, VisionIO... cameras) {
    drive =
        new Drive(config, driveIO.gyroInstalled(), driveIO.gyro(), driveIO.modules(), scheduler);
    vision = new Vision(drive::addVisionMeasurement, cameras);

    // An Xbox stick reads negative when pushed forward or left.
    teleopDrive =
        TeleopDrive.create(
            drive,
            config.caps(),
            () -> -driver.getLeftY(),
            () -> -driver.getLeftX(),
            () -> -driver.getRightX(),
            () -> driver.getController().getLeftBumperButton());
    lockWheels = drive.runRepeatedly(drive::stopWithX).named("Lock Wheels");
    zeroHeading = TeleopDrive.zeroHeading(drive);
    // Needs no mechanism, so it works while disabled with the wheels turned by hand.
    printWheelOffsets =
        Command.noRequirements(coroutine -> System.out.print(drive.wheelOffsetReport()))
            .named("Print Wheel Offsets");
    characterizeFeedforward = FeedforwardCharacterization.create(drive);
    steerCheck =
        drive
            .runRepeatedly(() -> drive.runSteerCheck(STEER_CHECK_VOLTS))
            .whenExited(drive::stop)
            .named("Steer Check");
    var autos = new Autos(drive, config.caps());
    autos.publish();
    // The pick is read when auto starts. The driver can change it any time before that.
    runPickedAuto =
        Command.noRequirements(coroutine -> coroutine.await(autos.selected())).named("Auto");
  }

  public void periodic() {
    // Read the sensors first so commands see this loop's values.
    drive.periodic();
    // After Drive, so a camera pose from this loop has wheel data to line up with.
    vision.periodic();
    refreshBindings();
    CONTROLLER_ALERT.set(!driver.getHID().isConnected());

    // v3 removes a failed command and rethrows its RuntimeException. Catch it so robotPeriodic()
    // can finish. An Error isn't caught and still escapes.
    try {
      scheduler.run();
    } catch (RuntimeException e) {
      schedulerFaults++;
      lastSchedulerFault = e.getClass().getSimpleName() + ": " + e.getMessage();
      if (schedulerFaults == 1) {
        // Once per boot. A command that throws every loop would flood the console otherwise.
        e.printStackTrace();
      }
    }
  }

  // The scheduler drops a binding when the DS mode or opmode it was made in ends. One made with
  // no opmode picked lasts until the mode changes, and one made under an opmode lasts until a
  // different opmode is picked. So the bindings get made again whenever that happens.
  private void refreshBindings() {
    RobotMode mode = RobotState.getRobotMode();
    long opMode = RobotState.getOpModeId();
    boolean stillBound = mode == boundMode && (boundOpMode == 0 || opMode == boundOpMode);
    if (stillBound) {
      return;
    }
    boundMode = mode;
    boundOpMode = opMode;

    if (mode == RobotMode.TELEOPERATED) {
      drive.setDefaultCommand(teleopDrive);
      driver.x().whileTrue(lockWheels);
      driver.menu().onTrue(zeroHeading);
    } else if (mode == RobotMode.AUTONOMOUS) {
      autoEnabled.onTrue(runPickedAuto);
    } else if (mode == RobotMode.UTILITY) {
      driver.a().onTrue(printWheelOffsets);
      driver.b().whileTrue(characterizeFeedforward);
      driver.x().whileTrue(steerCheck);
    }
  }

  Scheduler scheduler() {
    return scheduler;
  }

  Drive drive() {
    return drive;
  }

  public int schedulerFaults() {
    return schedulerFaults;
  }

  public String lastSchedulerFault() {
    return lastSchedulerFault;
  }
}

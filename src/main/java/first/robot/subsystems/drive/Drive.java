package first.robot.subsystems.drive;

import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.io.GyroIO;
import first.robot.subsystems.drive.io.GyroIOInputsAutoLogged;
import first.robot.subsystems.drive.io.ModuleIO;
import java.util.Locale;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.util.Alert;

/**
 * The swerve drive. Commands call runVelocity() with robot-relative velocities, and this is the
 * only class that sends anything to the modules.
 *
 * <p>v3 mechanisms don't get a periodic() call from the scheduler. Whoever owns the Drive has to
 * call periodic() every loop, before the scheduler runs.
 */
public class Drive implements Mechanism {
  private static final SwerveModuleVelocity[] NO_SETPOINTS = new SwerveModuleVelocity[0];

  // periodic() runs before the scheduler, so a normal loop counts 1 and the drive stops on the
  // fourth periodic() after the last request, about 80 ms.
  // The 80 ms hasn't been checked against real loop times on the robot (#52).
  static final int MAX_LOOPS_WITHOUT_REQUEST = 3;

  static final double ALERT_DEBOUNCE_SECONDS = 0.5;

  // Alert ids have to be unique in the program, and tests build more than one Drive, so these
  // are shared.
  static final Alert GYRO_ALERT =
      new Alert(
          "drive-gyro-disconnected",
          "Gyro disconnected. Heading is coming from the wheels.",
          Alert.Level.MEDIUM);
  static final Alert MOTOR_ALERT =
      new Alert("drive-motor-disconnected", "Swerve motor disconnected.", Alert.Level.HIGH);

  private final Scheduler scheduler;
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules;
  private final Rotation2d[] xAngles;
  private final SwerveDriveKinematics kinematics;
  private final SwerveDrivePoseEstimator poseEstimator;
  private final double maxSpeedMetersPerSec;
  // False in sim, where there's no gyro to alert about.
  private final boolean gyroInstalled;
  private final Debouncer gyroDebouncer = new Debouncer(ALERT_DEBOUNCE_SECONDS);
  private final Debouncer motorDebouncer = new Debouncer(ALERT_DEBOUNCE_SECONDS);

  // The heading we give the pose estimator. It's the gyro yaw plus gyroOffset, or the wheels'
  // guess while the gyro is gone.
  private Rotation2d heading = Rotation2d.ZERO;
  private Rotation2d gyroOffset = Rotation2d.ZERO;
  private boolean gyroWasConnected;
  // Null until the first wheel reading comes in.
  private SwerveModulePosition[] lastPositions;
  private int invalidRequests;
  private boolean driving;
  private int loopsSinceRequest;
  private boolean requestTimedOut;

  public Drive(
      RobotConfig config,
      boolean gyroInstalled,
      GyroIO gyroIO,
      ModuleIO[] moduleIOs,
      Scheduler scheduler) {
    var moduleConfigs = config.drive().modules();
    if (moduleIOs.length != moduleConfigs.size()) {
      throw new IllegalArgumentException(
          "got " + moduleIOs.length + " module IOs for " + moduleConfigs.size() + " modules");
    }
    this.scheduler = scheduler;
    this.gyroIO = gyroIO;
    this.gyroInstalled = gyroInstalled;
    maxSpeedMetersPerSec = config.caps().maxSpeedMetersPerSec();
    kinematics = config.drive().kinematics();

    modules = new Module[moduleIOs.length];
    xAngles = new Rotation2d[moduleIOs.length];
    var startPositions = new SwerveModulePosition[moduleIOs.length];
    for (int i = 0; i < modules.length; i++) {
      var moduleConfig = moduleConfigs.get(i);
      modules[i] =
          new Module(moduleIOs[i], moduleConfig.name(), config.drive().wheelRadiusMeters());
      xAngles[i] = new Rotation2d(moduleConfig.location().getX(), moduleConfig.location().getY());
      startPositions[i] = new SwerveModulePosition();
    }
    poseEstimator = new SwerveDrivePoseEstimator(kinematics, heading, startPositions, Pose2d.ZERO);
  }

  @Override
  public String getName() {
    return "Drive";
  }

  // Mechanism defaults to Scheduler.getDefault(), which RobotContainer doesn't use.
  @Override
  public Scheduler getRegisteredScheduler() {
    return scheduler;
  }

  public void periodic() {
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (var module : modules) {
      module.periodic();
    }

    // A motor controller keeps running its last setpoint by itself. Clear it while disabled, and
    // when whatever was driving stops asking.
    if (RobotState.isDisabled()) {
      stop();
    } else if (driving && ++loopsSinceRequest > MAX_LOOPS_WITHOUT_REQUEST) {
      stop();
      requestTimedOut = true;
    }

    updateOdometry();
    updateAlerts();
    var measured = getModuleVelocities();
    Logger.recordOutput("Drive/Measured", measured);
    Logger.recordOutput("Drive/MeasuredVelocities", kinematics.toChassisVelocities(measured));
    Logger.recordOutput("Drive/Pose", getPose());
    Logger.recordOutput("Drive/InvalidRequests", invalidRequests);
    Logger.recordOutput("Drive/RequestTimedOut", requestTimedOut);
  }

  private void updateOdometry() {
    int samples = Integer.MAX_VALUE;
    for (var module : modules) {
      samples = Math.min(samples, module.getOdometryPositions().length);
    }
    double[] timestamps = modules[0].getOdometryTimestamps();

    for (int sample = 0; sample < samples; sample++) {
      var positions = new SwerveModulePosition[modules.length];
      for (int i = 0; i < modules.length; i++) {
        positions[i] = modules[i].getOdometryPositions()[sample];
      }
      boolean gyroConnected = gyroInputs.connected;
      Rotation2d yaw =
          sample < gyroInputs.odometryYawPositions.length
              ? gyroInputs.odometryYawPositions[sample]
              : gyroInputs.yawPosition;

      if (lastPositions == null) {
        // The first reading only sets the starting point, so a drive position that doesn't
        // start at 0 can't move the pose.
        lastPositions = positions;
        if (gyroConnected) {
          gyroOffset = heading.minus(yaw);
        }
        gyroWasConnected = gyroConnected;
        poseEstimator.resetPosition(heading, positions, getPose());
        continue;
      }

      Rotation2d wheelHeading =
          heading.plus(new Rotation2d(kinematics.toTwist2d(lastPositions, positions).dtheta));
      if (gyroConnected) {
        // The gyro just showed up or came back. Line it up with the heading we tracked from the
        // wheels so the pose doesn't jump.
        if (!gyroWasConnected) {
          gyroOffset = wheelHeading.minus(yaw);
        }
        heading = yaw.plus(gyroOffset);
      } else {
        heading = wheelHeading;
      }
      gyroWasConnected = gyroConnected;
      lastPositions = positions;
      poseEstimator.updateWithTime(timestamps[sample], heading, positions);
    }
  }

  private void updateAlerts() {
    GYRO_ALERT.set(gyroInstalled && gyroDebouncer.calculate(!gyroInputs.connected));

    String missing = "";
    for (var module : modules) {
      if (!module.driveConnected()) {
        missing += " " + module.name() + " drive";
      }
      if (!module.turnConnected()) {
        missing += " " + module.name() + " turn";
      }
    }
    if (!missing.isEmpty()) {
      MOTOR_ALERT.setText("Swerve motor disconnected:" + missing);
    }
    MOTOR_ALERT.set(motorDebouncer.calculate(!missing.isEmpty()));
  }

  /** Drives at robot-relative velocities. Wheel speeds get scaled down to the configured max. */
  public void runVelocity(ChassisVelocities velocities) {
    Logger.recordOutput("Drive/Requested", velocities);
    if (!Double.isFinite(velocities.vx)
        || !Double.isFinite(velocities.vy)
        || !Double.isFinite(velocities.omega)) {
      invalidRequests++;
      stop();
      return;
    }

    if (velocities.vx == 0.0 && velocities.vy == 0.0 && velocities.omega == 0.0) {
      // At zero speed the kinematics hand back the last angles they were asked for, which can be
      // from before the wheels got pushed around. Use where the wheels really are so they don't
      // turn.
      kinematics.resetHeadings(getModuleAngles());
    }
    runModules(velocities);
  }

  /** Puts every motor in neutral. */
  public void stop() {
    for (var module : modules) {
      module.stop();
    }
    driving = false;
    Logger.recordOutput("Drive/Setpoints", NO_SETPOINTS);
    Logger.recordOutput("Drive/SetpointsOptimized", NO_SETPOINTS);
  }

  /** Stops and turns the wheels into an X so the robot is hard to push. */
  public void stopWithX() {
    kinematics.resetHeadings(xAngles);
    runModules(new ChassisVelocities());
  }

  private void runModules(ChassisVelocities velocities) {
    var setpoints =
        SwerveDriveKinematics.desaturateWheelVelocities(
            kinematics.toSwerveModuleVelocities(
                velocities.discretize(LoggedRobot.defaultPeriodSecs)),
            maxSpeedMetersPerSec);
    noteRequest();
    var optimized = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      optimized[i] = modules[i].runSetpoint(setpoints[i]);
    }
    Logger.recordOutput("Drive/Setpoints", setpoints);
    Logger.recordOutput("Drive/SetpointsOptimized", optimized);
  }

  /** Runs every drive motor at the same voltage with the wheels straight, to measure kS and kV. */
  public void runCharacterization(double volts) {
    for (var module : modules) {
      module.runCharacterization(volts);
    }
    noteRequest();
  }

  /** Runs every turn motor at the same voltage, to see which way positive turns the modules. */
  public void runSteerCheck(double volts) {
    for (var module : modules) {
      module.runSteerCheck(volts);
    }
    noteRequest();
  }

  /** Average wheel speed in radians per second. */
  public double getCharacterizationVelocity() {
    double total = 0.0;
    for (var module : modules) {
      // A drive motor that's out reads 0 and would pull the average down. NaN tells the ramp to
      // skip this sample.
      if (!module.driveConnected()) {
        return Double.NaN;
      }
      total += module.getDriveVelocityRadPerSec();
    }
    return total / modules.length;
  }

  private void noteRequest() {
    driving = true;
    loopsSinceRequest = 0;
    requestTimedOut = false;
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  public void setPose(Pose2d pose) {
    var positions = lastPositions != null ? lastPositions : getModulePositions();
    poseEstimator.resetPosition(heading, positions, pose);
  }

  /** timestampSeconds is when the picture was taken. */
  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    poseEstimator.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  /** One line per module with the offset to put in config, for when the wheels are squared up. */
  public String wheelOffsetReport() {
    var report = new StringBuilder("Wheel offsets, with every wheel pointing straight ahead:\n");
    for (var module : modules) {
      // A comma for the decimal point would paste in as new Rotation2d(x, y), a different angle.
      report.append(
          String.format(
              Locale.ROOT,
              "  %s: new Rotation2d(%.4f)  (reads %.1f degrees with the offset it has now)%n",
              module.name(),
              module.getAbsoluteAngleRad(),
              module.getAngle().getDegrees()));
    }
    return report.toString();
  }

  /** Measured robot-relative velocities. */
  public ChassisVelocities getChassisVelocities() {
    return kinematics.toChassisVelocities(getModuleVelocities());
  }

  private Rotation2d[] getModuleAngles() {
    var angles = new Rotation2d[modules.length];
    for (int i = 0; i < modules.length; i++) {
      angles[i] = modules[i].getAngle();
    }
    return angles;
  }

  private SwerveModulePosition[] getModulePositions() {
    var positions = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }

  private SwerveModuleVelocity[] getModuleVelocities() {
    var velocities = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      velocities[i] = modules[i].getVelocity();
    }
    return velocities;
  }
}

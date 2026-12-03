package first.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.FakeDriverStation;
import first.robot.RobotIdentity;
import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.io.FakeGyroIO;
import first.robot.subsystems.drive.io.FakeModuleIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.SimHooks;

class DriveTest {
  private static final double EPSILON = 1e-6;

  private final RobotConfig config = RobotConfig.forIdentity(RobotIdentity.SIM);
  private final double wheelRadius = config.drive().wheelRadiusMeters();
  private final double maxSpeed = config.caps().maxSpeedMetersPerSec();
  private final FakeGyroIO gyro = new FakeGyroIO();
  private final FakeModuleIO[] modules = FakeModuleIO.four();
  private final Drive drive = newDrive(true);

  @BeforeAll
  static void startHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void enable() {
    FakeDriverStation.enableTeleop();
    // The alert debounce reads the clock, so tests move it by hand.
    SimHooks.pauseTiming();
  }

  @AfterEach
  void resumeClock() {
    SimHooks.resumeTiming();
  }

  private Drive newDrive(boolean gyroInstalled) {
    return new Drive(config, gyroInstalled, gyro, modules, Scheduler.createIndependentScheduler());
  }

  private void waitOutTheDebounce(Drive drive) {
    SimHooks.stepTiming(Drive.ALERT_DEBOUNCE_SECONDS + 0.1);
    drive.periodic();
  }

  private void run(ChassisVelocities velocities, int loops) {
    for (int i = 0; i < loops; i++) {
      drive.runVelocity(velocities);
      drive.periodic();
    }
  }

  @Test
  void cappingKeepsTheSlowerWheelsSlower() {
    // Run it twice so the wheels are already turned and cosine scaling is out of the picture.
    var velocities = new ChassisVelocities(maxSpeed, 0, config.caps().maxAngularRadPerSec());
    run(velocities, 2);

    double fastest = 0;
    double slowest = Double.MAX_VALUE;
    for (var module : modules) {
      double speed = Math.abs(module.velocityRadPerSec * wheelRadius);
      fastest = Math.max(fastest, speed);
      slowest = Math.min(slowest, speed);
    }
    assertEquals(maxSpeed, fastest, EPSILON);
    assertTrue(slowest < maxSpeed - 0.1, "inside wheels should be slower, got " + slowest);
  }

  @Test
  void nanOrInfinityStopsTheDrive() {
    run(new ChassisVelocities(1, 0, 0), 2);

    drive.runVelocity(new ChassisVelocities(Double.NaN, 0, 0));
    assertAllNeutral();

    run(new ChassisVelocities(1, 0, 0), 1);
    drive.runVelocity(new ChassisVelocities(0, Double.POSITIVE_INFINITY, 0));
    assertAllNeutral();

    run(new ChassisVelocities(1, 0, 0), 1);
    drive.runVelocity(new ChassisVelocities(0, 0, Double.NEGATIVE_INFINITY));
    assertAllNeutral();
  }

  @Test
  void stopPutsEveryMotorInNeutral() {
    run(new ChassisVelocities(1, 0.5, 1), 2);

    drive.stop();

    assertAllNeutral();
  }

  @Test
  void disablingStopsTheDrive() {
    run(new ChassisVelocities(1, 0, 0), 2);

    FakeDriverStation.disable();
    drive.periodic();
    assertAllNeutral();

    // Enabling again doesn't bring back the old request.
    FakeDriverStation.enableTeleop();
    drive.periodic();
    assertAllNeutral();
  }

  @Test
  void stopsAfterMissedRequests() {
    run(new ChassisVelocities(1, 0, 0), 2);

    for (int i = 0; i < Drive.MAX_LOOPS_WITHOUT_REQUEST - 1; i++) {
      drive.periodic();
      assertFalse(modules[0].driveNeutral, "stopped after only " + (i + 1) + " missed loops");
    }
    drive.periodic();
    assertAllNeutral();

    run(new ChassisVelocities(1, 0, 0), 2);
    assertEquals(1.0, modules[0].velocityRadPerSec * wheelRadius, EPSILON);
  }

  @Test
  void characterizationStopsAfterMissedRequests() {
    drive.periodic();
    drive.runCharacterization(2.0);
    assertEquals(2.0, modules[0].velocityRadPerSec, EPSILON);

    for (int i = 0; i <= Drive.MAX_LOOPS_WITHOUT_REQUEST; i++) {
      drive.periodic();
    }

    assertAllNeutral();
  }

  @Test
  void zeroSpeedLeavesTheWheelsWhereTheyAre() {
    for (var module : modules) {
      module.angle = Rotation2d.fromDegrees(45);
    }
    drive.periodic();

    drive.runVelocity(new ChassisVelocities());

    for (var module : modules) {
      assertEquals(45.0, module.angle.getDegrees(), EPSILON);
      assertEquals(0.0, module.velocityRadPerSec, EPSILON);
      assertFalse(module.turnNeutral, "the wheel should be holding its angle");
    }
  }

  @Test
  void stopWithXPointsEveryWheelAtTheCenter() {
    drive.periodic();

    drive.stopWithX();

    var moduleConfigs = config.drive().modules();
    for (int i = 0; i < modules.length; i++) {
      // A wheel pointing at the center and one pointing straight away from it are the same X.
      var location = moduleConfigs.get(i).location();
      var offLine = modules[i].angle.minus(new Rotation2d(location.getX(), location.getY()));
      assertEquals(0.0, offLine.getSin(), EPSILON, moduleConfigs.get(i).name());
      assertEquals(0.0, modules[i].velocityRadPerSec, EPSILON);
    }
    assertEquals(45.0, Math.abs(modules[0].angle.getDegrees()), EPSILON);
  }

  @Test
  void drivingForwardMovesThePoseForward() {
    // One extra loop for the first reading, see firstReadingDoesNotMoveThePose.
    run(new ChassisVelocities(1, 0, 0), 51);

    assertEquals(1.0, drive.getPose().getX(), EPSILON);
    assertEquals(0.0, drive.getPose().getY(), EPSILON);
    assertEquals(1.0, drive.getChassisVelocities().vx, EPSILON);
  }

  @Test
  void firstReadingDoesNotMoveThePose() {
    // A loop with no samples isn't the first reading.
    for (var module : modules) {
      module.hasSample = false;
    }
    drive.periodic();
    for (var module : modules) {
      module.positionRad = 100.0;
      module.hasSample = true;
    }

    drive.periodic();
    drive.periodic();

    assertEquals(Pose2d.ZERO, drive.getPose());
  }

  @Test
  void headingFollowsTheGyro() {
    drive.periodic();
    gyro.yawRad = 0.5;

    drive.periodic();

    assertEquals(0.5, drive.getRotation().getRadians(), EPSILON);
  }

  @Test
  void gyroStartingAngleDoesNotTurnThePose() {
    gyro.yawRad = 2.0;

    drive.periodic();
    drive.periodic();

    assertEquals(0.0, drive.getRotation().getRadians(), EPSILON);
  }

  @Test
  void headingFollowsTheWheelsWithoutAGyro() {
    gyro.connected = false;
    var spin = new ChassisVelocities(0, 0, 1);
    run(spin, 1);
    double start = drive.getRotation().getRadians();

    run(spin, 50);

    assertEquals(1.0, drive.getRotation().getRadians() - start, EPSILON);
  }

  @Test
  void gyroComingBackDoesNotJumpTheHeading() {
    gyro.connected = false;
    var spin = new ChassisVelocities(0, 0, 1);
    run(spin, 1);
    double start = drive.getRotation().getRadians();
    run(spin, 25);

    // The gyro comes back reading something that has nothing to do with our heading.
    gyro.connected = true;
    gyro.yawRad = 2.0;
    run(spin, 1);

    assertEquals(26 * FakeModuleIO.LOOP_SECONDS, drive.getRotation().getRadians() - start, EPSILON);
  }

  @Test
  void headingFollowsTheGyroAgainOnceItIsBack() {
    gyro.connected = false;
    var spin = new ChassisVelocities(0, 0, 1);
    run(spin, 10);
    gyro.connected = true;
    gyro.yawRad = 2.0;
    run(spin, 1);
    double atReconnect = drive.getRotation().getRadians();

    // The wheels turned 0.02 rad this loop. The gyro says 0.3, and the gyro wins.
    gyro.yawRad += 0.3;
    run(spin, 1);

    assertEquals(0.3, drive.getRotation().getRadians() - atReconnect, EPSILON);
  }

  @Test
  void setPoseMovesThePose() {
    run(new ChassisVelocities(1, 0, 0), 5);
    var pose = new Pose2d(3, 2, Rotation2d.fromDegrees(90));

    drive.setPose(pose);

    assertEquals(pose.getX(), drive.getPose().getX(), EPSILON);
    assertEquals(pose.getY(), drive.getPose().getY(), EPSILON);
    assertEquals(90.0, drive.getRotation().getDegrees(), EPSILON);

    // Robot-relative forward is field +y now.
    run(new ChassisVelocities(1, 0, 0), 50);
    assertEquals(3.0, drive.getPose().getX(), EPSILON);
    assertEquals(3.0, drive.getPose().getY(), EPSILON);
  }

  @Test
  void wrongNumberOfModulesIsRejected() {
    var three = new FakeModuleIO[] {new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()};

    assertThrows(
        IllegalArgumentException.class,
        () -> new Drive(config, true, gyro, three, Scheduler.createIndependentScheduler()));
  }

  @Test
  void wheelOffsetReportUsesTheRawEncoderAngle() {
    modules[0].absoluteRad = 1.2345;
    modules[0].angle = Rotation2d.fromDegrees(3);
    modules[3].absoluteRad = 6.1;
    drive.periodic();

    var lines = drive.wheelOffsetReport().lines().toList();

    assertEquals(5, lines.size());
    assertEquals(
        "  FrontLeft: new Rotation2d(1.2345)  (reads 3.0 degrees with the offset it has now)",
        lines.get(1));
    assertTrue(lines.get(4).startsWith("  BackRight: new Rotation2d(6.1000)"), lines.get(4));
  }

  @Test
  void gyroAlertComesOnAfterTheDebounce() {
    drive.periodic();
    assertFalse(Drive.GYRO_ALERT.get());

    gyro.connected = false;
    drive.periodic();
    assertFalse(Drive.GYRO_ALERT.get(), "a single missed reading shouldn't alert");

    waitOutTheDebounce(drive);
    assertTrue(Drive.GYRO_ALERT.get());

    gyro.connected = true;
    drive.periodic();
    assertFalse(Drive.GYRO_ALERT.get());
  }

  @Test
  void simDoesNotAlertAboutItsMissingGyro() {
    var simDrive = newDrive(false);
    gyro.connected = false;

    simDrive.periodic();
    waitOutTheDebounce(simDrive);

    assertFalse(Drive.GYRO_ALERT.get());
  }

  @Test
  void motorAlertNamesWhatIsDisconnected() {
    drive.periodic();
    assertFalse(Drive.MOTOR_ALERT.get());

    modules[0].turnConnected = false;
    modules[3].driveConnected = false;
    drive.periodic();
    waitOutTheDebounce(drive);

    assertTrue(Drive.MOTOR_ALERT.get());
    assertEquals(
        "Swerve motor disconnected: FrontLeft turn BackRight drive", Drive.MOTOR_ALERT.getText());

    modules[0].turnConnected = true;
    modules[3].driveConnected = true;
    drive.periodic();
    assertFalse(Drive.MOTOR_ALERT.get());
  }

  private void assertAllNeutral() {
    for (var module : modules) {
      assertTrue(module.driveNeutral);
      assertTrue(module.turnNeutral);
      assertEquals(0.0, module.velocityRadPerSec, EPSILON);
    }
  }
}

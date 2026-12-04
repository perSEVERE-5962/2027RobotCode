package first.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.FakeDriverStation;
import first.robot.RobotIdentity;
import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.io.FakeGyroIO;
import first.robot.subsystems.drive.io.FakeModuleIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.simulation.SimHooks;

class DriveToPoseTest {
  private final RobotConfig config = RobotConfig.forIdentity(RobotIdentity.SIM);
  private final FakeGyroIO gyro = new FakeGyroIO();
  private final FakeModuleIO[] modules = FakeModuleIO.four();
  private final Scheduler scheduler = Scheduler.createIndependentScheduler();
  private final Drive drive = new Drive(config, true, gyro, modules, scheduler);

  @BeforeAll
  static void startHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void enable() {
    FakeDriverStation.enableAuto();
    // The timeout goes by the clock, so the tests move it one loop at a time.
    SimHooks.pauseTiming();
    // The gyro is off so the heading follows what the fake wheels do.
    gyro.connected = false;
    drive.periodic();
  }

  @AfterEach
  void resumeClock() {
    SimHooks.resumeTiming();
  }

  private Command start(Pose2d goal, double timeoutSeconds) {
    var command = DriveToPose.create(drive, config.caps(), () -> goal, timeoutSeconds);
    scheduler.schedule(command);
    return command;
  }

  /** Returns how many loops it ran. Quits at maxLoops even if the command is still going. */
  private int runUntilDone(Command command, int maxLoops) {
    int loops = 0;
    do {
      SimHooks.stepTiming(FakeModuleIO.LOOP_SECONDS);
      drive.periodic();
      scheduler.run();
      loops++;
    } while (scheduler.isScheduledOrRunning(command) && loops < maxLoops);
    return loops;
  }

  private void assertStopped() {
    for (var module : modules) {
      assertTrue(module.driveNeutral);
      assertTrue(module.turnNeutral);
    }
  }

  @Test
  void getsToThePoseAndStops() {
    var goal = new Pose2d(1.5, -0.8, Rotation2d.fromDegrees(90));

    var command = start(goal, 10.0);
    int loops = runUntilDone(command, 500);

    assertFalse(scheduler.isScheduledOrRunning(command), "still running after " + loops + " loops");
    assertTrue(DriveToPose.isAt(drive.getPose(), goal), "ended at " + drive.getPose());
    assertStopped();
  }

  @Test
  void turnsTheShortWay() {
    drive.setPose(new Pose2d(0, 0, Rotation2d.fromDegrees(170)));
    var goal = new Pose2d(0, 0, Rotation2d.fromDegrees(-170));

    var command = start(goal, 10.0);
    drive.periodic();
    scheduler.run();
    drive.periodic();
    scheduler.run();
    drive.periodic();

    // 170 to -170 is 20 degrees going up through 180, not 340 going down through zero.
    assertTrue(drive.getChassisVelocities().omega > 0.0, "turning the long way");
    runUntilDone(command, 500);
    assertTrue(DriveToPose.isAt(drive.getPose(), goal), "ended at " + drive.getPose());
  }

  @Test
  void neverGoesFasterThanTheCap() {
    start(new Pose2d(8, 6, Rotation2d.ZERO), 10.0);
    double fastest = 0.0;

    for (int i = 0; i < 60; i++) {
      drive.periodic();
      scheduler.run();
      var velocities = drive.getChassisVelocities();
      fastest = Math.max(fastest, Math.hypot(velocities.vx, velocities.vy));
    }

    assertEquals(config.caps().teleopMetersPerSec(), fastest, 1e-6);
  }

  @Test
  void givesUpAtTheTimeoutAndStops() {
    var command = start(new Pose2d(50, 0, Rotation2d.ZERO), 0.5);

    int loops = runUntilDone(command, 500);

    assertEquals(0.5 / FakeModuleIO.LOOP_SECONDS, loops, 2.0);
    assertFalse(scheduler.isScheduledOrRunning(command));
    assertStopped();
  }

  // After a late loop the next one starts right away instead of making up the missed ones.
  @Test
  void aLateLoopDoesNotStretchTheTimeout() {
    var command = start(new Pose2d(50, 0, Rotation2d.ZERO), 0.5);
    runUntilDone(command, 5);

    SimHooks.stepTiming(0.6);
    int loops = runUntilDone(command, 500);

    assertTrue(loops <= 2, "kept going for " + loops + " more loops");
    assertStopped();
  }

  @Test
  void cancelingStopsTheDrive() {
    var command = start(new Pose2d(8, 0, Rotation2d.ZERO), 10.0);
    runUntilDone(command, 10);

    scheduler.cancel(command);

    assertStopped();
  }

  @Test
  void targetIsReadWhenTheCommandStarts() {
    drive.setPose(new Pose2d(2, 3, Rotation2d.fromDegrees(90)));
    var command =
        DriveToPose.create(
            drive,
            config.caps(),
            () -> drive.getPose().plus(new Transform2d(1.0, 0.0, Rotation2d.ZERO)),
            10.0);
    scheduler.schedule(command);

    runUntilDone(command, 500);

    // One meter ahead of a robot facing field +y.
    assertTrue(
        DriveToPose.isAt(drive.getPose(), new Pose2d(2, 4, Rotation2d.fromDegrees(90))),
        "ended at " + drive.getPose());
  }
}

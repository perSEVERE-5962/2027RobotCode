package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.commands.Autos;
import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.io.FakeGyroIO;
import first.robot.subsystems.drive.io.FakeModuleIO;
import first.robot.subsystems.vision.io.FakeVisionIO;
import first.robot.subsystems.vision.io.VisionIO.PoseObservation;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

class RobotContainerTest {
  private static final double EPSILON = 1e-6;

  private final RobotConfig config = RobotConfig.forIdentity(RobotIdentity.SIM);
  private final FakeModuleIO[] modules = FakeModuleIO.four();
  private final FakeVisionIO camera = new FakeVisionIO();
  private RobotContainer container;
  private XboxControllerSim pad;

  @BeforeEach
  void startTeleopWithHandsOff() {
    // The fake DS starts HAL, and HAL has to be up before a simulated controller gets made.
    FakeDriverStation.enableTeleop();
    container =
        new RobotContainer(config, new IoFactory.DriveIO(true, new FakeGyroIO(), modules), camera);
    pad = new XboxControllerSim(0);
    pad.setLeftX(0);
    pad.setLeftY(0);
    pad.setRightX(0);
    pad.setAButton(false);
    pad.setBButton(false);
    pad.setXButton(false);
    pad.setMenuButton(false);
    pad.setLeftBumperButton(false);
    FakeDriverStation.send();
  }

  private void loop(int loops) {
    for (int i = 0; i < loops; i++) {
      container.periodic();
    }
  }

  private List<String> driveCommands() {
    return container.drive().getRunningCommands().stream().map(Command::name).toList();
  }

  private double frontLeftMetersPerSec() {
    return modules[0].velocityRadPerSec * config.drive().wheelRadiusMeters();
  }

  @Test
  void aThrowingCommandDoesNotStopTheLoop() {
    var scheduler = container.scheduler();
    var ticks = new ArrayList<Integer>();

    Command victim =
        new DummyMechanism("A", scheduler, true).runRepeatedly(() -> ticks.add(1)).named("Victim");
    Command thrower =
        new DummyMechanism("B", scheduler, true)
            .run(
                coroutine -> {
                  coroutine.yield();
                  throw new IllegalStateException("boom");
                })
            .named("Thrower");

    scheduler.schedule(victim);
    scheduler.schedule(thrower);

    // First cycle runs both, second cycle is the throw.
    container.periodic();
    container.periodic();
    int ticksAtTheThrow = ticks.size();

    loop(3);

    assertEquals(1, container.schedulerFaults());
    assertEquals("IllegalStateException: boom", container.lastSchedulerFault());
    assertFalse(scheduler.isScheduledOrRunning(thrower));
    assertTrue(scheduler.isScheduledOrRunning(victim));
    assertTrue(ticks.size() > ticksAtTheThrow, "victim should keep running after the throw");
  }

  @Test
  void driveRunsOnTheContainersScheduler() {
    assertSame(container.scheduler(), container.drive().getRegisteredScheduler());
  }

  @Test
  void aCleanLoopCountsNothing() {
    var scheduler = container.scheduler();
    var ticks = new ArrayList<Integer>();

    scheduler.schedule(
        new DummyMechanism("A", scheduler, true).runRepeatedly(() -> ticks.add(1)).named("Fine"));
    loop(3);

    assertEquals(3, ticks.size());
    assertEquals(0, container.schedulerFaults());
    assertEquals("", container.lastSchedulerFault());
  }

  @Test
  void anErrorStillEscapes() {
    var scheduler = container.scheduler();

    scheduler.schedule(
        new DummyMechanism("A", scheduler, true)
            .run(
                coroutine -> {
                  coroutine.yield();
                  throw new AssertionError("fatal");
                })
            .named("Fatal"));

    container.periodic();
    assertThrows(AssertionError.class, container::periodic);
    assertEquals(0, container.schedulerFaults());
  }

  @Test
  void teleopDriveOnlyRunsInTeleop() {
    loop(2);
    assertEquals(List.of("Teleop Drive"), driveCommands());

    FakeDriverStation.enableAuto();
    loop(2);
    assertEquals(List.of(), driveCommands());

    // Coming back has to bind it again, and only once.
    FakeDriverStation.enableTeleop();
    loop(2);
    assertEquals(List.of("Teleop Drive"), driveCommands());
  }

  // Drive isn't controllable while disabled, so the scheduler cancels its commands on disable.
  @Test
  void aCanceledAutoDoesNotComeBackOnEnable() {
    FakeDriverStation.enableAuto();
    var drive = container.drive();
    Command auto =
        drive.runRepeatedly(() -> drive.runVelocity(new ChassisVelocities(1, 0, 0))).named("Auto");
    container.scheduler().schedule(auto);
    loop(3);
    assertEquals(1.0, frontLeftMetersPerSec(), EPSILON);

    FakeDriverStation.disable();
    loop(1);
    assertFalse(container.scheduler().isScheduledOrRunning(auto));

    FakeDriverStation.enableAuto();
    loop(3);

    assertEquals(List.of(), driveCommands());
    assertTrue(modules[0].driveNeutral);
  }

  // No opmode at first, then one gets picked. The bindings from before are still good, so
  // making them again would double them up and restart the default command every loop.
  @Test
  void pickingAnOpmodeLaterDoesNotBindTwice() {
    loop(2);
    var teleop = container.drive().getDefaultCommand();
    int run = container.scheduler().runId(teleop);

    FakeDriverStation.pick(RobotMode.TELEOPERATED, "Teleop", true);
    loop(5);

    assertEquals(run, container.scheduler().runId(teleop));
    assertEquals(List.of("Teleop Drive"), driveCommands());
  }

  @Test
  void teleopDriveComesBackAfterADisable() {
    loop(2);
    FakeDriverStation.disable();
    loop(2);
    assertEquals(List.of(), driveCommands());

    FakeDriverStation.enableTeleop();
    loop(2);

    assertEquals(List.of("Teleop Drive"), driveCommands());
  }

  @Test
  void pushingTheStickForwardDrivesForward() {
    pad.setLeftY(-1);
    FakeDriverStation.send();

    loop(3);

    assertEquals(config.caps().teleopMetersPerSec(), frontLeftMetersPerSec(), EPSILON);
    assertEquals(0.0, modules[0].angle.getDegrees(), EPSILON);
  }

  @Test
  void pushingTheStickLeftDrivesLeft() {
    pad.setLeftX(-1);
    FakeDriverStation.send();

    loop(3);

    assertEquals(config.caps().teleopMetersPerSec(), frontLeftMetersPerSec(), EPSILON);
    assertEquals(90.0, modules[0].angle.getDegrees(), EPSILON);
  }

  @Test
  void leftBumperDrivesRobotRelative() {
    container.drive().setPose(new Pose2d(0, 0, Rotation2d.fromDegrees(90)));
    pad.setLeftY(-1);
    pad.setLeftBumperButton(true);
    FakeDriverStation.send();

    loop(3);

    assertEquals(config.caps().teleopMetersPerSec(), frontLeftMetersPerSec(), EPSILON);
    assertEquals(0.0, modules[0].angle.getDegrees(), EPSILON);
  }

  @Test
  void holdingXLocksTheWheels() {
    loop(2);
    pad.setXButton(true);
    FakeDriverStation.send();
    loop(2);

    assertEquals(List.of("Lock Wheels"), driveCommands());
    assertEquals(45.0, Math.abs(modules[0].angle.getDegrees()), EPSILON);

    pad.setXButton(false);
    FakeDriverStation.send();
    loop(2);

    assertEquals(List.of("Teleop Drive"), driveCommands());
  }

  @Test
  void menuZeroesTheHeading() {
    container.drive().setPose(new Pose2d(0, 0, Rotation2d.fromDegrees(90)));
    loop(2);

    pad.setMenuButton(true);
    FakeDriverStation.send();
    loop(2);

    assertEquals(0.0, container.drive().getRotation().getDegrees(), EPSILON);
  }

  @Test
  void unpluggedControllerAlerts() {
    loop(1);
    assertFalse(RobotContainer.CONTROLLER_ALERT.get());

    // A controller with no axes and no buttons is what the DS reports for an empty slot.
    pad.setAxesAvailable(0);
    pad.setButtonsAvailable(0);
    pad.setPOVsAvailable(0);
    FakeDriverStation.send();
    loop(1);

    assertTrue(RobotContainer.CONTROLLER_ALERT.get());
  }

  @Test
  void utilityAPrintsWheelOffsetsWhileDisabled() {
    FakeDriverStation.selectUtility();
    modules[1].absoluteRad = 2.5;
    pad.setAButton(true);
    FakeDriverStation.send();
    var console = new ByteArrayOutputStream();
    var realConsole = System.out;
    System.setOut(new PrintStream(console));
    try {
      loop(2);
    } finally {
      System.setOut(realConsole);
      pad.setAButton(false);
    }

    assertTrue(
        console.toString().contains("FrontRight: new Rotation2d(2.5000)"), console.toString());
  }

  @Test
  void holdingBInUtilityRunsTheFeedforwardRamp() {
    FakeDriverStation.enableUtility();
    pad.setBButton(true);
    FakeDriverStation.send();
    loop(2);
    assertEquals(List.of("Feedforward Characterization"), driveCommands());

    pad.setBButton(false);
    FakeDriverStation.send();
    loop(2);
    assertEquals(List.of(), driveCommands());
  }

  @Test
  void holdingXInUtilityRunsTheSteerCheck() {
    FakeDriverStation.enableUtility();
    pad.setXButton(true);
    FakeDriverStation.send();
    loop(2);
    assertEquals(List.of("Steer Check"), driveCommands());
    assertEquals(RobotContainer.STEER_CHECK_VOLTS, modules[0].turnVolts, EPSILON);
    assertTrue(modules[0].driveNeutral);

    // Letting go stops the steer motors right away, not after Drive's request timeout.
    pad.setXButton(false);
    FakeDriverStation.send();
    loop(1);
    assertEquals(List.of(), driveCommands());
    assertTrue(modules[0].turnNeutral);
  }

  @Test
  void cameraPosesReachTheDrive() {
    container.drive().setPose(new Pose2d(2, 2, Rotation2d.ZERO));

    for (int i = 1; i <= 100; i++) {
      camera.pending.add(
          new PoseObservation(
              i * FakeModuleIO.LOOP_SECONDS, new Pose3d(2.5, 2, 0, Rotation3d.ZERO), 0.0, 2, 2.0));
      container.periodic();
    }

    assertEquals(2.5, container.drive().getPose().getX(), 0.05);
  }

  @Test
  void pickedAutoRunsEveryTimeAutoIsEnabled() {
    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DRIVE_FORWARD, false);
    loop(5);
    assertEquals(List.of(), driveCommands());

    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DRIVE_FORWARD, true);
    loop(2);
    assertEquals(List.of("Drive To Pose"), driveCommands());
    loop(200);

    assertEquals(List.of(), driveCommands());
    assertEquals(1.0, container.drive().getPose().getX(), 0.05);
    assertTrue(modules[0].driveNeutral);

    FakeDriverStation.disable();
    loop(2);
    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DRIVE_FORWARD, true);
    loop(200);

    assertEquals(2.0, container.drive().getPose().getX(), 0.1);
  }

  @Test
  void autoPickedLateStillRuns() {
    FakeDriverStation.enableAuto();
    FakeDriverStation.disable();
    loop(2);
    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DRIVE_FORWARD, false);
    loop(2);

    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DRIVE_FORWARD, true);
    loop(200);

    assertEquals(1.0, container.drive().getPose().getX(), 0.05);
  }

  @Test
  void autoCutShortByDisableCanRunAgain() {
    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DRIVE_FORWARD, true);
    loop(10);
    assertEquals(List.of("Drive To Pose"), driveCommands());

    FakeDriverStation.disable();
    loop(2);
    assertEquals(List.of(), driveCommands());
    assertTrue(modules[0].driveNeutral);
    double stoppedAt = container.drive().getPose().getX();
    assertTrue(stoppedAt < 0.9, "it should have been cut short, got to " + stoppedAt);

    // The second run aims one meter past wherever the first one was stopped.
    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DRIVE_FORWARD, true);
    loop(200);

    assertEquals(List.of(), driveCommands());
    assertEquals(stoppedAt + 1.0, container.drive().getPose().getX(), 0.05);
  }

  @Test
  void teleopEntryComesBackAfterADisable() {
    FakeDriverStation.pick(RobotMode.TELEOPERATED, Autos.TELEOP, true);
    loop(2);
    FakeDriverStation.pick(RobotMode.TELEOPERATED, Autos.TELEOP, false);
    loop(2);
    assertEquals(List.of(), driveCommands());

    FakeDriverStation.pick(RobotMode.TELEOPERATED, Autos.TELEOP, true);
    loop(2);
    var teleop = container.drive().getDefaultCommand();
    int run = container.scheduler().runId(teleop);
    loop(5);

    assertEquals(List.of("Teleop Drive"), driveCommands());
    assertEquals(run, container.scheduler().runId(teleop));
  }

  @Test
  void autoWithNothingPickedDoesNotMove() {
    FakeDriverStation.enableAuto();

    loop(20);

    assertEquals(List.of(), driveCommands());
    assertEquals(0.0, container.drive().getPose().getX(), EPSILON);
    assertEquals(0, container.schedulerFaults(), container.lastSchedulerFault());
  }

  @Test
  void pickingAnotherAutoDropsTheFirstOne() {
    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DRIVE_FORWARD, false);
    loop(2);
    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DO_NOTHING, false);
    loop(2);

    FakeDriverStation.pick(RobotMode.AUTONOMOUS, Autos.DO_NOTHING, true);
    loop(20);

    assertEquals(List.of(), driveCommands());
    assertEquals(0.0, container.drive().getPose().getX(), EPSILON);
    assertEquals(0, container.schedulerFaults(), container.lastSchedulerFault());
  }

  @Test
  void opModeListHasAllFourEntries() {
    var entries = new HashSet<String>();
    for (var option : DriverStationSim.getOpModeOptions()) {
      entries.add(option.getMode() + " " + option.name);
    }

    assertEquals(
        Set.of(
            "AUTONOMOUS " + Autos.DO_NOTHING,
            "AUTONOMOUS " + Autos.DRIVE_FORWARD,
            "TELEOPERATED " + Autos.TELEOP,
            "UTILITY " + Autos.BRING_UP),
        entries);
  }

  @Test
  void teleopEntryOnTheListDrives() {
    FakeDriverStation.pick(RobotMode.TELEOPERATED, Autos.TELEOP, true);
    pad.setLeftY(-1);
    FakeDriverStation.send();

    loop(3);

    assertEquals(List.of("Teleop Drive"), driveCommands());
    assertEquals(config.caps().teleopMetersPerSec(), frontLeftMetersPerSec(), EPSILON);
  }

  @Test
  void buttonsStillWorkAfterAuto() {
    loop(2);
    FakeDriverStation.enableAuto();
    loop(2);
    FakeDriverStation.enableTeleop();
    loop(2);

    pad.setXButton(true);
    FakeDriverStation.send();
    loop(2);

    assertEquals(List.of("Lock Wheels"), driveCommands());
  }
}

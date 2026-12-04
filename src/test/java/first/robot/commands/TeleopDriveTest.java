package first.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.robot.FakeDriverStation;
import first.robot.RobotIdentity;
import first.robot.config.RobotConfig;
import first.robot.config.RobotConfig.SpeedCaps;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.io.FakeGyroIO;
import first.robot.subsystems.drive.io.FakeModuleIO;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class TeleopDriveTest {
  private static final double EPSILON = 1e-6;

  private final RobotConfig config = RobotConfig.forIdentity(RobotIdentity.SIM);
  private final SpeedCaps caps = config.caps();
  private final Scheduler scheduler = Scheduler.createIndependentScheduler();
  private final Drive drive =
      new Drive(config, true, new FakeGyroIO(), FakeModuleIO.four(), scheduler);

  private double forward;
  private double left;
  private double turn;
  private boolean robotRelative;

  @BeforeEach
  void startTeleop() {
    FakeDriverStation.enableTeleop();
    scheduler.schedule(
        TeleopDrive.create(
            drive, caps, () -> forward, () -> left, () -> turn, () -> robotRelative));
  }

  // The wheels turn before they speed up, so give it three loops. The last periodic() picks up
  // the speed the third loop asked for.
  private void loop() {
    for (int i = 0; i < 3; i++) {
      drive.periodic();
      scheduler.run();
    }
    drive.periodic();
  }

  @Test
  void fullStickIsTheTeleopCap() {
    var velocities = TeleopDrive.scale(1, 0, 0, caps);

    assertEquals(caps.teleopMetersPerSec(), velocities.vx, EPSILON);
    assertEquals(0.0, velocities.vy, EPSILON);
    assertEquals(0.0, velocities.omega, EPSILON);
  }

  @Test
  void stickInsideTheDeadbandIsZero() {
    var velocities = TeleopDrive.scale(0.06, -0.06, 0.09, caps);

    assertEquals(0.0, velocities.vx, EPSILON);
    assertEquals(0.0, velocities.vy, EPSILON);
    assertEquals(0.0, velocities.omega, EPSILON);
  }

  @Test
  void stickCornerIsNotFasterThanStraight() {
    var velocities = TeleopDrive.scale(1, 1, 0, caps);

    assertEquals(caps.teleopMetersPerSec(), Math.hypot(velocities.vx, velocities.vy), EPSILON);
    assertEquals(velocities.vx, velocities.vy, EPSILON);
  }

  @Test
  void halfStickIsLessThanHalfSpeed() {
    var velocities = TeleopDrive.scale(0, -0.55, 0, caps);

    // 0.55 is halfway between the deadband and full stick, and a half squared is a quarter.
    assertEquals(-0.25 * caps.teleopMetersPerSec(), velocities.vy, EPSILON);
  }

  @Test
  void turnKeepsItsSign() {
    assertEquals(caps.maxAngularRadPerSec(), TeleopDrive.scale(0, 0, 1, caps).omega, EPSILON);
    assertEquals(-caps.maxAngularRadPerSec(), TeleopDrive.scale(0, 0, -1, caps).omega, EPSILON);
    assertEquals(
        -0.25 * caps.maxAngularRadPerSec(), TeleopDrive.scale(0, 0, -0.55, caps).omega, EPSILON);
  }

  @Test
  void forwardStickDrivesAwayFromTheBlueWall() {
    drive.setPose(new Pose2d(0, 0, Rotation2d.fromDegrees(90)));
    forward = 1;

    loop();

    // Facing field +y, so field +x is to the robot's right.
    assertEquals(0.0, drive.getChassisVelocities().vx, EPSILON);
    assertEquals(-caps.teleopMetersPerSec(), drive.getChassisVelocities().vy, EPSILON);
  }

  @Test
  void forwardStickDrivesAwayFromTheRedWall() {
    FakeDriverStation.setAlliance(AllianceStationID.RED_1);
    forward = 1;

    loop();

    assertEquals(-caps.teleopMetersPerSec(), drive.getChassisVelocities().vx, EPSILON);
    assertEquals(0.0, drive.getChassisVelocities().vy, EPSILON);
  }

  @Test
  void robotRelativeIgnoresTheHeading() {
    drive.setPose(new Pose2d(0, 0, Rotation2d.fromDegrees(90)));
    robotRelative = true;
    forward = 1;

    loop();

    assertEquals(caps.teleopMetersPerSec(), drive.getChassisVelocities().vx, EPSILON);
    assertEquals(0.0, drive.getChassisVelocities().vy, EPSILON);
  }

  @Test
  void zeroHeadingMakesForwardMeanForward() {
    drive.setPose(new Pose2d(1, 2, Rotation2d.fromDegrees(90)));
    scheduler.schedule(TeleopDrive.zeroHeading(drive));
    forward = 1;

    loop();

    assertEquals(caps.teleopMetersPerSec(), drive.getChassisVelocities().vx, EPSILON);
    assertEquals(0.0, drive.getChassisVelocities().vy, EPSILON);
  }

  @Test
  void zeroHeadingOnRedFacesTheBlueWall() {
    FakeDriverStation.setAlliance(AllianceStationID.RED_1);
    scheduler.schedule(TeleopDrive.zeroHeading(drive));
    forward = 1;

    loop();

    assertEquals(180.0, Math.abs(drive.getRotation().getDegrees()), EPSILON);
    assertEquals(caps.teleopMetersPerSec(), drive.getChassisVelocities().vx, EPSILON);
  }
}

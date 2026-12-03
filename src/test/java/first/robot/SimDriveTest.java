package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.config.RobotConfig;
import first.robot.config.RobotConfig.DriveConfig;
import first.robot.config.RobotConfig.ModuleConfig;
import first.robot.subsystems.drive.io.GyroIO;
import first.robot.subsystems.drive.io.ModuleIO;
import first.robot.subsystems.drive.io.ModuleIOSparkSim;
import java.util.ArrayList;
import java.util.OptionalInt;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.XboxControllerSim;

/**
 * A simulated controller drives the real RobotContainer and Drive on top of R2's SPARK code, with
 * sim motors and no gyro. It's one test so SPARK ids 1 to 8 only get opened once (see
 * ModuleIOSparkTest). No other test opens a SPARK on those ids.
 */
class SimDriveTest {
  private RobotContainer container;

  @BeforeAll
  static void startHal() {
    assertTrue(HAL.initialize());
  }

  private static RobotConfig configWithItsOwnCanIds() {
    var sim = RobotConfig.forIdentity(RobotIdentity.SIM);
    var modules = new ArrayList<ModuleConfig>();
    int canId = 1;
    for (var module : sim.drive().modules()) {
      modules.add(
          new ModuleConfig(
              module.name(),
              module.busId(),
              canId++,
              canId++,
              OptionalInt.empty(),
              module.absoluteEncoderOffset(),
              module.driveInverted(),
              module.location()));
    }
    var drive = sim.drive();
    return new RobotConfig(
        new DriveConfig(
            modules,
            drive.gyroBusId(),
            drive.gyroCanId(),
            drive.wheelRadiusMeters(),
            drive.driveGearRatio(),
            drive.turnGearRatio()),
        sim.caps(),
        sim.cameras());
  }

  private void loop(int loops) {
    for (int i = 0; i < loops; i++) {
      container.periodic();
    }
  }

  @Test
  void sparkSimDrivesAndTurnsFromTheController() {
    FakeDriverStation.enableTeleop();
    var config = configWithItsOwnCanIds();
    var modules = new ModuleIO[config.drive().modules().size()];
    for (int i = 0; i < modules.length; i++) {
      modules[i] =
          new ModuleIOSparkSim(
              config.drive().modules().get(i),
              config.drive().driveGearRatio(),
              config.drive().turnGearRatio());
    }
    container = new RobotContainer(config, new IoFactory.DriveIO(false, new GyroIO() {}, modules));
    var pad = new XboxControllerSim(0);
    var drive = container.drive();
    double teleopCap = config.caps().teleopMetersPerSec();

    // Two seconds of full forward stick.
    pad.setLeftY(-1);
    pad.setLeftX(0);
    pad.setRightX(0);
    FakeDriverStation.send();
    loop(100);

    assertEquals(teleopCap, drive.getChassisVelocities().vx, 0.3);
    assertTrue(drive.getPose().getX() > 0.5 * 2.0 * teleopCap, "only got to " + drive.getPose());
    assertEquals(0.0, drive.getPose().getY(), 0.1);
    assertEquals(0.0, drive.getRotation().getRadians(), 0.05);

    pad.setLeftY(0);
    FakeDriverStation.send();
    loop(100);
    assertEquals(0.0, drive.getChassisVelocities().vx, 0.05);

    // One second of full turn, counterclockwise.
    pad.setRightX(-1);
    FakeDriverStation.send();
    loop(50);
    pad.setRightX(0);
    FakeDriverStation.send();
    loop(100);

    double turned = drive.getRotation().getRadians();
    assertTrue(turned > 0.5 * config.caps().maxAngularRadPerSec(), "only turned " + turned);

    // Field-relative: forward on the stick is still field +x after the turn.
    double xBefore = drive.getPose().getX();
    double yBefore = drive.getPose().getY();
    pad.setLeftY(-1);
    FakeDriverStation.send();
    loop(100);
    assertTrue(drive.getPose().getX() - xBefore > 0.5 * 2.0 * teleopCap, "at " + drive.getPose());
    assertEquals(yBefore, drive.getPose().getY(), 0.3);

    FakeDriverStation.disable();
    loop(100);
    assertEquals(0.0, drive.getChassisVelocities().vx, 0.05);
  }
}

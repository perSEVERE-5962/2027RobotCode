package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.config.RobotConfig;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

/**
 * Runs the same robot ./gradlew run starts, with the real RobotContainer on the IO the factory
 * picks for sim. That's the comp bot's Talon code and config on simulated motors, so this test
 * waits in real time (see ModuleIOTalonFXSim).
 */
class SimRobotTest {
  private static final double TIMEOUT_SECONDS = 5.0;

  private RobotContainer container;

  @BeforeAll
  static void startHal() {
    assertTrue(HAL.initialize());
    // Tests that ran before this one in the same JVM can leave buttons held on the sim
    // controller, and a held X locks the wheels.
    DriverStationSim.resetData();
  }

  private void runUntil(BooleanSupplier condition) throws InterruptedException {
    long end = System.nanoTime() + (long) (TIMEOUT_SECONDS * 1e9);
    do {
      Thread.sleep(10);
      container.periodic();
    } while (!condition.getAsBoolean() && System.nanoTime() < end);
  }

  @Test
  void talonSimDrivesFromTheController() throws InterruptedException {
    FakeDriverStation.enableTeleop();
    var config = RobotConfig.forIdentity(RobotIdentity.SIM);
    container =
        new RobotContainer(config, IoFactory.drive(Constants.Mode.SIM, RobotIdentity.SIM, config));
    var pad = new XboxControllerSim(0);
    var drive = container.drive();
    double teleopCap = config.caps().teleopMetersPerSec();

    pad.setLeftY(-1);
    pad.setLeftX(0);
    pad.setRightX(0);
    FakeDriverStation.send();
    runUntil(() -> drive.getPose().getX() > 2.0);

    assertTrue(drive.getPose().getX() > 2.0, "only got to " + drive.getPose());
    assertEquals(teleopCap, drive.getChassisVelocities().vx, 0.3);

    pad.setLeftY(0);
    FakeDriverStation.send();
    runUntil(() -> Math.abs(drive.getChassisVelocities().vx) < 0.02);
    assertEquals(0.0, drive.getChassisVelocities().vx, 0.02);
    assertEquals(0.0, drive.getPose().getY(), 0.1);
    assertEquals(0.0, drive.getRotation().getRadians(), 0.05);

    // Full turn, counterclockwise. The heading comes from the wheels.
    pad.setRightX(-1);
    FakeDriverStation.send();
    runUntil(() -> drive.getRotation().getRadians() > 0.5);
    assertTrue(drive.getRotation().getRadians() > 0.5, "only turned " + drive.getRotation());

    // A disabled robot stops, even with the stick still held.
    FakeDriverStation.disable();
    runUntil(() -> Math.abs(drive.getChassisVelocities().omega) < 0.02);
    double headingWhenStopped = drive.getRotation().getRadians();
    for (int i = 0; i < 20; i++) {
      Thread.sleep(10);
      container.periodic();
    }
    assertEquals(0.0, drive.getChassisVelocities().omega, 0.02);
    assertEquals(headingWhenStopped, drive.getRotation().getRadians(), 0.01);
  }
}

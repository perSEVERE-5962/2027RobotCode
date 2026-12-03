package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.io.GyroIOInputsAutoLogged;
import first.robot.subsystems.drive.io.ModuleIOInputsAutoLogged;
import first.robot.subsystems.drive.io.ModuleIOSpark;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.hardware.hal.HAL;

class IoFactoryTest {
  @ParameterizedTest
  @EnumSource(
      value = Constants.Mode.class,
      names = {"SIM", "REPLAY"})
  void everyModuleGetsAnIOOffTheRobot(Constants.Mode mode) {
    for (var identity : RobotIdentity.values()) {
      var config = RobotConfig.forIdentity(identity);

      var io = IoFactory.drive(mode, identity, config);

      assertEquals(config.drive().modules().size(), io.modules().length, identity.name());
      for (var module : io.modules()) {
        assertFalse(module instanceof ModuleIOSpark, "hardware IO built off the robot");
      }
    }
  }

  // This is the only test that can build R2's real IO. REVLib throws if the same CAN id is opened
  // twice in one JVM.
  @Test
  void r2GetsSparkModules() {
    assertTrue(HAL.initialize());
    var config = RobotConfig.forIdentity(RobotIdentity.PRACTICE_BOT);

    var io = IoFactory.drive(Constants.Mode.REAL, RobotIdentity.PRACTICE_BOT, config);

    assertTrue(io.gyroInstalled());
    assertEquals(4, io.modules().length);
    for (var module : io.modules()) {
      assertInstanceOf(ModuleIOSpark.class, module);
    }
  }

  @Test
  void compBotDoesNotGetSparkModules() {
    var config = RobotConfig.forIdentity(RobotIdentity.COMP_BOT);

    var io = IoFactory.drive(Constants.Mode.REAL, RobotIdentity.COMP_BOT, config);

    assertEquals(4, io.modules().length);
    for (var module : io.modules()) {
      assertFalse(module instanceof ModuleIOSpark);
    }
  }

  @Test
  void simHasNoGyro() {
    var io = IoFactory.drive(Constants.Mode.SIM, RobotIdentity.SIM, simConfig());

    assertFalse(io.gyroInstalled());
    var inputs = new GyroIOInputsAutoLogged();
    io.gyro().updateInputs(inputs);

    assertFalse(inputs.connected);
  }

  @Test
  void replayLeavesTheLoggedInputsAlone() {
    var io = IoFactory.drive(Constants.Mode.REPLAY, RobotIdentity.SIM, simConfig());

    assertTrue(io.gyroInstalled(), "replay should alert like the robot it's replaying did");
    for (var module : io.modules()) {
      var inputs = new ModuleIOInputsAutoLogged();
      inputs.driveConnected = true;
      inputs.drivePositionRad = 1.5;
      module.updateInputs(inputs);
      assertTrue(inputs.driveConnected);
      assertEquals(1.5, inputs.drivePositionRad);
    }
    var gyroInputs = new GyroIOInputsAutoLogged();
    gyroInputs.connected = true;
    io.gyro().updateInputs(gyroInputs);
    assertTrue(gyroInputs.connected);
  }

  private static RobotConfig simConfig() {
    return RobotConfig.forIdentity(RobotIdentity.SIM);
  }
}

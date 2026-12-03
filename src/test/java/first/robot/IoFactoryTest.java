package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.io.GyroIOInputsAutoLogged;
import first.robot.subsystems.drive.io.ModuleIOInputsAutoLogged;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

class IoFactoryTest {
  @ParameterizedTest
  @EnumSource(RobotIdentity.class)
  void everyModuleGetsAnIO(RobotIdentity identity) {
    var config = RobotConfig.forIdentity(identity);

    for (var mode : Constants.Mode.values()) {
      var io = IoFactory.drive(mode, identity, config);
      assertEquals(config.drive().modules().size(), io.modules().length, mode.name());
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

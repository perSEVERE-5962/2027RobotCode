package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.config.RobotConfig;
import first.robot.config.RobotConfig.CameraConfig;
import first.robot.subsystems.drive.io.GyroIOInputsAutoLogged;
import first.robot.subsystems.drive.io.GyroIOPigeon2;
import first.robot.subsystems.drive.io.ModuleIOInputsAutoLogged;
import first.robot.subsystems.drive.io.ModuleIOSpark;
import first.robot.subsystems.drive.io.ModuleIOSparkSim;
import first.robot.subsystems.drive.io.ModuleIOTalonFX;
import first.robot.subsystems.drive.io.ModuleIOTalonFXSim;
import first.robot.subsystems.vision.io.VisionIOInputsAutoLogged;
import first.robot.subsystems.vision.io.VisionIOPhotonVision;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Transform3d;

class IoFactoryTest {
  @BeforeAll
  static void startHal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void r2GetsSparkModules() {
    var config = RobotConfig.forIdentity(RobotIdentity.PRACTICE_BOT);

    var io = IoFactory.drive(Constants.Mode.REAL, RobotIdentity.PRACTICE_BOT, config);

    assertTrue(io.gyroInstalled());
    assertInstanceOf(GyroIOPigeon2.class, io.gyro());
    assertEquals(4, io.modules().length);
    for (var module : io.modules()) {
      assertFalse(module instanceof ModuleIOSparkSim, "the real robot got simulated motors");
      assertInstanceOf(ModuleIOSpark.class, module);
    }
  }

  @Test
  void compBotGetsTalonModules() {
    var config = RobotConfig.forIdentity(RobotIdentity.COMP_BOT);

    var io = IoFactory.drive(Constants.Mode.REAL, RobotIdentity.COMP_BOT, config);

    assertTrue(io.gyroInstalled());
    assertInstanceOf(GyroIOPigeon2.class, io.gyro());
    assertEquals(4, io.modules().length);
    for (var module : io.modules()) {
      assertFalse(module instanceof ModuleIOTalonFXSim, "the real robot got simulated motors");
      assertInstanceOf(ModuleIOTalonFX.class, module);
    }
  }

  @Test
  void simGetsSimulatedTalonsAndNoGyro() {
    var io = IoFactory.drive(Constants.Mode.SIM, RobotIdentity.SIM, simConfig());

    assertFalse(io.gyroInstalled());
    assertEquals(4, io.modules().length);
    for (var module : io.modules()) {
      assertInstanceOf(ModuleIOTalonFXSim.class, module);
    }
    var inputs = new GyroIOInputsAutoLogged();
    io.gyro().updateInputs(inputs);
    assertFalse(inputs.connected);
  }

  @Test
  void replayLeavesTheLoggedInputsAlone() {
    var io = IoFactory.drive(Constants.Mode.REPLAY, RobotIdentity.SIM, simConfig());

    assertTrue(io.gyroInstalled(), "replay should alert like the robot it's replaying did");
    assertEquals(4, io.modules().length);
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

  @Test
  void everyConfiguredCameraGetsAnIO() {
    var base = simConfig();
    var config =
        new RobotConfig(
            base.drive(),
            base.caps(),
            List.of(
                new CameraConfig("front", new Transform3d()),
                new CameraConfig("back", new Transform3d())));

    for (var mode : Constants.Mode.values()) {
      var cameras = IoFactory.vision(mode, config);
      assertEquals(2, cameras.length, mode.name());
      assertEquals(
          mode == Constants.Mode.REAL, cameras[0] instanceof VisionIOPhotonVision, mode.name());
    }
    assertEquals(0, IoFactory.vision(Constants.Mode.REAL, base).length);
  }

  @Test
  void simCamerasArePluggedInButSeeNothing() {
    var base = simConfig();
    var config =
        new RobotConfig(
            base.drive(), base.caps(), List.of(new CameraConfig("front", new Transform3d())));
    var inputs = new VisionIOInputsAutoLogged();

    IoFactory.vision(Constants.Mode.SIM, config)[0].updateInputs(inputs);

    assertTrue(inputs.connected);
    assertEquals(0, inputs.poseObservations.length);
  }

  private static RobotConfig simConfig() {
    return RobotConfig.forIdentity(RobotIdentity.SIM);
  }
}

package first.robot.subsystems.drive.io;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.FakeDriverStation;
import first.robot.config.RobotConfig.ModuleConfig;
import java.util.OptionalInt;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Runs the real ModuleIOSpark code against REV's simulated SPARKs. REVLib throws if a SPARK CAN id
 * gets opened twice, so every test here gets SPARK ids nothing else opens.
 */
class ModuleIOSparkTest {
  private static final double DRIVE_GEAR_RATIO = 5.0;
  private static final double TURN_GEAR_RATIO = 46.0;
  private static final double OFFSET_RAD = 0.5;

  private static int nextCanId = 44;

  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private ModuleIOSparkSim io;

  @BeforeAll
  static void startHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void enable() {
    FakeDriverStation.enableTeleop();
  }

  private void build(double offsetRad) {
    io =
        new ModuleIOSparkSim(
            new ModuleConfig(
                "Test",
                2,
                nextCanId++,
                nextCanId++,
                OptionalInt.empty(),
                new Rotation2d(offsetRad),
                false,
                Translation2d.ZERO),
            DRIVE_GEAR_RATIO,
            TURN_GEAR_RATIO);
  }

  private void run(int loops) {
    for (int i = 0; i < loops; i++) {
      io.updateInputs(inputs);
    }
  }

  @Test
  void simulatedSparksReportConnected() {
    build(0.0);

    run(1);

    assertTrue(inputs.driveConnected);
    assertTrue(inputs.turnConnected);
    assertEquals(1, inputs.odometryTimestamps.length);
  }

  @Test
  void driveReachesTheVelocityItWasGiven() {
    build(0.0);

    io.setDriveVelocity(20.0);
    run(150);

    assertEquals(20.0, io.wheelRadPerSec(), 1.0);
    assertEquals(io.wheelRadPerSec(), inputs.driveVelocityRadPerSec, 0.05);
    // SparkSim.iterate() adds up its own position from the velocity, so it's a bit off the model.
    assertEquals(io.wheelRad(), inputs.drivePositionRad, 0.5);
    assertEquals(inputs.drivePositionRad, inputs.odometryDrivePositionsRad[0], "odometry sample");
  }

  @Test
  void positionStartsAtZeroAfterACodeRestart() {
    build(0.0);
    io.setDriveRotations(500.0);

    run(1);
    assertEquals(0.0, inputs.drivePositionRad, 0.01);

    io.setDriveVelocity(20.0);
    run(100);
    assertEquals(io.wheelRad(), inputs.drivePositionRad, 0.5);
  }

  @Test
  void negativeVelocityDrivesBackwards() {
    build(0.0);

    io.setDriveVelocity(-20.0);
    run(150);

    assertEquals(-20.0, io.wheelRadPerSec(), 1.0);
    assertTrue(inputs.drivePositionRad < 0.0, "position " + inputs.drivePositionRad);
  }

  @Test
  void openLoopZeroStopsTheWheel() {
    build(0.0);
    io.setDriveVelocity(20.0);
    run(100);

    io.setDriveOpenLoop(0.0);
    run(150);

    assertEquals(0.0, inputs.driveVelocityRadPerSec, 0.5);
    assertEquals(0.0, inputs.driveAppliedVolts, 0.01);
  }

  @Test
  void disabledRobotDoesNotDrive() {
    build(0.0);
    FakeDriverStation.disable();

    io.setDriveVelocity(20.0);
    run(100);

    assertEquals(0.0, io.wheelRadPerSec(), 1e-6);
  }

  @Test
  void turnGoesToTheAngleAndStays() {
    build(0.0);

    // 3.1 and -3.1 are next to each other going through 180 degrees, so this crosses the wrap.
    for (double radians : new double[] {Math.PI / 2, -Math.PI / 2, 3.1, -3.1, 0.0}) {
      var target = new Rotation2d(radians);
      io.setTurnPosition(target);
      run(150);

      assertEquals(0.0, inputs.turnPosition.minus(target).getRadians(), 0.03, "at " + radians);
    }
  }

  @Test
  void openLoopVoltsReachBothMotors() {
    build(0.0);

    io.setDriveOpenLoop(2.0);
    io.setTurnOpenLoop(2.0);
    run(25);

    assertEquals(2.0, inputs.driveAppliedVolts, 0.05);
    assertEquals(2.0, inputs.turnAppliedVolts, 0.05);
    assertTrue(io.turnRadPerSec() > 1.0, "turning at " + io.turnRadPerSec());
    assertEquals(io.turnRadPerSec(), inputs.turnVelocityRadPerSec, 0.1);
  }

  @Test
  void offsetComesOutOfTheAngle() {
    build(OFFSET_RAD);
    io.setTurnRotations(0.25);

    run(1);

    assertEquals(Math.PI / 2, inputs.turnAbsoluteRad, 1e-3);
    assertEquals(Math.PI / 2 - OFFSET_RAD, inputs.turnPosition.getRadians(), 1e-3);
  }

  @Test
  void turnTargetsIncludeTheOffset() {
    build(OFFSET_RAD);

    io.setTurnPosition(Rotation2d.ZERO);
    run(150);

    assertEquals(0.0, inputs.turnPosition.getRadians(), 0.03);
    assertEquals(OFFSET_RAD, inputs.turnAbsoluteRad, 0.03);
  }
}

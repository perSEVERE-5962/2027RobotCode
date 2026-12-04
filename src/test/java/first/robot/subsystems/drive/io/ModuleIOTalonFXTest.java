package first.robot.subsystems.drive.io;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.FakeDriverStation;
import first.robot.config.RobotConfig.ModuleConfig;
import java.util.OptionalInt;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;

/** The tests wait in real time for the reason in ModuleIOTalonFXSim. */
class ModuleIOTalonFXTest {
  private static final double DRIVE_GEAR_RATIO = 6.03;
  private static final double TURN_GEAR_RATIO = 26.09;
  private static final double OFFSET_RAD = 0.5;
  private static final double TIMEOUT_SECONDS = 2.0;
  private static final double FREE_SPEED_RAD_PER_SEC =
      DCMotor.getKrakenX60(1).freeSpeed / DRIVE_GEAR_RATIO;

  // Every test gets its own ids so no two tests share a simulated device. Phoenix ids stop at 62
  // and the comp config uses 10 to 42, which leaves room for ten modules here.
  private static int nextCanId = 43;

  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private ModuleConfig config;
  private ModuleIOTalonFXSim io;
  // Sent again every loop, the way Drive sends its setpoints.
  private Runnable command = () -> {};

  @BeforeAll
  static void startHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void enable() {
    FakeDriverStation.enableTeleop();
  }

  private void build(double offsetRad, boolean driveInverted) {
    int driveCanId = nextCanId++;
    int turnCanId = nextCanId++;
    config =
        new ModuleConfig(
            "Test",
            2,
            driveCanId,
            turnCanId,
            // A CANcoder can share a number with a Talon. They're different kinds of device.
            OptionalInt.of(driveCanId),
            new Rotation2d(offsetRad),
            driveInverted,
            Translation2d.ZERO);
    io = new ModuleIOTalonFXSim(config, DRIVE_GEAR_RATIO, TURN_GEAR_RATIO);
  }

  private void step() {
    try {
      Thread.sleep(5);
    } catch (InterruptedException e) {
      throw new IllegalStateException(e);
    }
    command.run();
    io.updateInputs(inputs);
  }

  private void run(double seconds) {
    long end = System.nanoTime() + (long) (seconds * 1e9);
    while (System.nanoTime() < end) {
      step();
    }
  }

  // Doesn't fail at the timeout, so the test still has to assert.
  private void runUntil(BooleanSupplier condition) {
    long end = System.nanoTime() + (long) (TIMEOUT_SECONDS * 1e9);
    do {
      step();
    } while (!condition.getAsBoolean() && System.nanoTime() < end);
  }

  private boolean wheelIsAt(double radPerSec) {
    return Math.abs(io.wheelRadPerSec() - radPerSec) < 0.2
        && Math.abs(inputs.driveVelocityRadPerSec - radPerSec) < 0.2;
  }

  private void driveAt(double radPerSec) {
    command = () -> io.setDriveVelocity(radPerSec);
    runUntil(() -> wheelIsAt(radPerSec));
    // Long enough to tell a speed it holds from one it's passing through.
    run(0.1);
  }

  // Waits for a full stop, so a position read afterward isn't still changing.
  private void stopTheWheel() {
    command = () -> io.setDriveOpenLoop(0.0);
    runUntil(
        () ->
            Math.abs(io.wheelRadPerSec()) < 0.01 && Math.abs(inputs.driveVelocityRadPerSec) < 0.01);
    run(0.05);
  }

  private double turnError(Rotation2d target) {
    return inputs.turnPosition.minus(target).getRadians();
  }

  private boolean turnIsAt(Rotation2d target) {
    return Math.abs(turnError(target)) < 0.01 && Math.abs(inputs.turnVelocityRadPerSec) < 0.1;
  }

  private void turnTo(Rotation2d target) {
    command = () -> io.setTurnPosition(target);
    runUntil(() -> turnIsAt(target));
  }

  @Test
  void simulatedDevicesReportConnected() {
    build(0.0, false);

    runUntil(() -> inputs.driveConnected && inputs.turnConnected);

    assertTrue(inputs.driveConnected);
    assertTrue(inputs.turnConnected);
    assertEquals(1, inputs.odometryTimestamps.length);
  }

  @Test
  void driveReachesVelocityBothWays() {
    build(0.0, false);
    runUntil(() -> inputs.driveConnected);
    double wheelStartRad = io.wheelRad();

    driveAt(20.0);
    assertEquals(20.0, io.wheelRadPerSec(), 0.3);
    assertEquals(20.0, inputs.driveVelocityRadPerSec, 0.3);

    stopTheWheel();
    assertTrue(io.wheelRad() - wheelStartRad > 1.0, "the wheel barely turned");
    assertEquals(io.wheelRad() - wheelStartRad, inputs.drivePositionRad, 0.05);
    assertEquals(inputs.drivePositionRad, inputs.odometryDrivePositionsRad[0], "odometry sample");

    driveAt(-20.0);
    assertEquals(-20.0, io.wheelRadPerSec(), 0.3);
    assertEquals(-20.0, inputs.driveVelocityRadPerSec, 0.3);
  }

  @Test
  void anInvertedDriveMotorStillReadsForward() {
    build(0.0, true);

    command = () -> io.setDriveVelocity(20.0);
    runUntil(() -> Math.abs(inputs.driveVelocityRadPerSec - 20.0) < 0.2);

    assertEquals(20.0, inputs.driveVelocityRadPerSec, 0.3);
    assertEquals(-20.0, io.wheelRadPerSec(), 0.3);
    assertTrue(inputs.drivePositionRad > 0.0, "position " + inputs.drivePositionRad);
  }

  // A code restart makes new objects for Talons that stayed powered and kept counting.
  @Test
  void positionStartsAtZeroAfterACodeRestart() {
    build(0.0, false);
    driveAt(20.0);
    stopTheWheel();
    double keptRad = io.wheelRad();
    assertTrue(keptRad > 1.0, "the wheel only turned " + keptRad);

    command = () -> {};
    io = new ModuleIOTalonFXSim(config, DRIVE_GEAR_RATIO, TURN_GEAR_RATIO);
    io.setWheelRad(keptRad);
    runUntil(() -> inputs.driveConnected);
    run(0.05);
    assertEquals(0.0, inputs.drivePositionRad, 0.01);

    driveAt(20.0);
    stopTheWheel();
    assertTrue(io.wheelRad() - keptRad > 1.0, "the wheel barely turned");
    assertEquals(io.wheelRad() - keptRad, inputs.drivePositionRad, 0.05);
  }

  @Test
  void openLoopVoltsReachBothMotors() {
    build(0.0, false);

    double speedAt3Volts = FREE_SPEED_RAD_PER_SEC * 3.0 / 12.0;
    command = () -> io.setDriveOpenLoop(3.0);
    runUntil(() -> wheelIsAt(speedAt3Volts));
    assertEquals(3.0, inputs.driveAppliedVolts, 0.05);
    assertEquals(speedAt3Volts, inputs.driveVelocityRadPerSec, 0.3);

    stopTheWheel();
    assertEquals(0.0, inputs.driveVelocityRadPerSec, 0.3);
    assertEquals(0.0, inputs.driveAppliedVolts, 0.01);

    command = () -> io.setTurnOpenLoop(1.0);
    runUntil(
        () -> inputs.turnVelocityRadPerSec > 1.0 && Math.abs(inputs.turnAppliedVolts - 1.0) < 0.05);
    assertEquals(1.0, inputs.turnAppliedVolts, 0.05);
    assertTrue(inputs.turnVelocityRadPerSec > 1.0, "turning at " + inputs.turnVelocityRadPerSec);

    command = () -> io.setTurnOpenLoop(0.0);
    runUntil(() -> Math.abs(inputs.turnVelocityRadPerSec) < 0.05);
    assertEquals(0.0, inputs.turnVelocityRadPerSec, 0.05);
  }

  @Test
  void disabledRobotDoesNotDrive() {
    build(0.0, false);
    FakeDriverStation.disable();
    // Phoenix's AutoFeedEnable only checks for a disable every 10 ms, so wait for it to catch up.
    run(0.25);

    command =
        () -> {
          io.setDriveVelocity(20.0);
          io.setTurnPosition(new Rotation2d(1.0));
        };
    run(0.3);

    assertTrue(inputs.driveConnected && inputs.turnConnected, "the module never answered");
    assertEquals(0.0, io.wheelRadPerSec(), 1e-6);
    assertEquals(0.0, inputs.turnPosition.getRadians(), 1e-3);
  }

  @Test
  void turnGoesToTheAngleAndStays() {
    build(0.0, false);

    for (double radians : new double[] {Math.PI / 2, 3.1, -3.1}) {
      var target = new Rotation2d(radians);
      turnTo(target);
      run(0.1);

      assertEquals(0.0, turnError(target), 0.03, "at " + radians);
    }
  }

  // Going from 3.1 to -3.1 the short way is 0.08 radians. The long way goes back through zero.
  @Test
  void turnTakesTheShortWayAcrossTheWrap() {
    build(0.0, false);
    var start = new Rotation2d(3.1);
    turnTo(start);
    assertEquals(0.0, turnError(start), 0.03);

    var target = new Rotation2d(-3.1);
    command = () -> io.setTurnPosition(target);
    long end = System.nanoTime() + (long) (TIMEOUT_SECONDS * 1e9);
    do {
      step();
      assertTrue(
          Math.abs(inputs.turnPosition.getRadians()) > 2.0,
          "went the long way, at " + inputs.turnPosition.getRadians());
    } while (!turnIsAt(target) && System.nanoTime() < end);
    assertEquals(0.0, turnError(target), 0.03);
  }

  @Test
  void offsetComesOutOfTheAngle() {
    build(OFFSET_RAD, false);
    io.setTurnRotations(0.25);

    runUntil(() -> Math.abs(inputs.turnAbsoluteRad - Math.PI / 2) < 1e-3);

    assertEquals(Math.PI / 2, inputs.turnAbsoluteRad, 1e-3);
    assertEquals(Math.PI / 2 - OFFSET_RAD, inputs.turnPosition.getRadians(), 1e-3);
  }

  @Test
  void turnTargetsIncludeTheOffset() {
    build(OFFSET_RAD, false);

    turnTo(Rotation2d.ZERO);
    run(0.1);

    assertEquals(0.0, inputs.turnPosition.getRadians(), 0.03);
    assertEquals(OFFSET_RAD, inputs.turnAbsoluteRad, 0.03);
  }

  @Test
  void aModuleWithNoEncoderIdIsRefused() {
    var noEncoder =
        new ModuleConfig(
            "Test", 2, 1, 2, OptionalInt.empty(), Rotation2d.ZERO, false, Translation2d.ZERO);

    assertThrows(
        IllegalArgumentException.class, () -> new ModuleIOTalonFX(noEncoder, DRIVE_GEAR_RATIO));
  }
}

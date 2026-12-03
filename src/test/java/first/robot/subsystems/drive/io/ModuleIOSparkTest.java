package first.robot.subsystems.drive.io;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.revrobotics.sim.SparkAbsoluteEncoderSim;
import com.revrobotics.sim.SparkMaxSim;
import first.robot.config.RobotConfig.ModuleConfig;
import java.util.OptionalInt;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/**
 * Runs the real ModuleIOSpark code against REV's simulated SPARKs. REVLib throws if a SPARK CAN id
 * gets opened twice, so every test here gets SPARK ids nothing else opens.
 */
class ModuleIOSparkTest {
  private static final double LOOP_SECONDS = 0.02;
  private static final double BATTERY_VOLTS = 12.0;
  private static final double DRIVE_GEAR_RATIO = 5.0;
  private static final double TURN_GEAR_RATIO = 46.0;
  private static final double OFFSET_RAD = 0.5;

  private static int nextCanId = 50;

  /** One module plus the simulated motors behind it. */
  private static final class Rig {
    final ModuleIOSpark io;
    final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
    final SparkMaxSim driveSim;
    final SparkMaxSim turnSim;
    final SparkAbsoluteEncoderSim turnEncoderSim;
    // These model the wheel side of each gearbox, so they report wheel radians without using
    // the IO's conversion.
    final DCMotorSim drivePlant = plant(DCMotor.getNEO(1), 0.025, DRIVE_GEAR_RATIO);
    final DCMotorSim turnPlant = plant(DCMotor.getNeo550(1), 0.02, TURN_GEAR_RATIO);

    Rig(Rotation2d offset) {
      int driveId = nextCanId++;
      int turnId = nextCanId++;
      io =
          new ModuleIOSpark(
              new ModuleConfig(
                  "Test",
                  2,
                  driveId,
                  turnId,
                  OptionalInt.empty(),
                  offset,
                  false,
                  Translation2d.ZERO),
              DRIVE_GEAR_RATIO);
      driveSim = new SparkMaxSim(io.driveSpark, DCMotor.getNEO(1));
      turnSim = new SparkMaxSim(io.turnSpark, DCMotor.getNeo550(1));
      turnEncoderSim = turnSim.getAbsoluteEncoderSim();
      driveSim.enable();
      turnSim.enable();
    }

    void run(int loops) {
      for (int i = 0; i < loops; i++) {
        drivePlant.setInputVoltage(driveSim.getAppliedOutput() * BATTERY_VOLTS);
        turnPlant.setInputVoltage(turnSim.getAppliedOutput() * BATTERY_VOLTS);
        drivePlant.update(LOOP_SECONDS);
        turnPlant.update(LOOP_SECONDS);

        // The sims take RPM at the sensor. The drive sensor is on the motor and the turn sensor
        // is on the module, after the gearbox.
        driveSim.iterate(
            rpm(drivePlant.getAngularVelocity()) * DRIVE_GEAR_RATIO, BATTERY_VOLTS, LOOP_SECONDS);
        turnSim.iterate(rpm(turnPlant.getAngularVelocity()), BATTERY_VOLTS, LOOP_SECONDS);
        setTurnRotations(turnSim.getPosition());

        io.updateInputs(inputs);
      }
    }

    // Wraps to 0 to 1 like the real encoder.
    void setTurnRotations(double rotations) {
      double wrapped = rotations - Math.floor(rotations);
      turnSim.setPosition(wrapped);
      turnEncoderSim.setPosition(wrapped);
    }
  }

  private static DCMotorSim plant(DCMotor motor, double inertiaKgM2, double gearRatio) {
    return new DCMotorSim(
        Models.singleJointedArmFromPhysicalConstants(motor, inertiaKgM2, gearRatio), motor);
  }

  private static double rpm(double radPerSec) {
    return radPerSec * 60.0 / (2.0 * Math.PI);
  }

  @BeforeAll
  static void startHal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void simulatedSparksReportConnected() {
    var rig = new Rig(Rotation2d.ZERO);

    rig.run(1);

    assertTrue(rig.inputs.driveConnected);
    assertTrue(rig.inputs.turnConnected);
    assertEquals(1, rig.inputs.odometryTimestamps.length);
  }

  @Test
  void driveReachesTheVelocityItWasGiven() {
    var rig = new Rig(Rotation2d.ZERO);

    rig.io.setDriveVelocity(20.0);
    rig.run(150);

    assertEquals(20.0, rig.drivePlant.getAngularVelocity(), 1.0);
    assertEquals(rig.drivePlant.getAngularVelocity(), rig.inputs.driveVelocityRadPerSec, 0.05);
    // SparkSim.iterate() adds up its own position from the velocity, so it's a bit off the model.
    assertEquals(rig.drivePlant.getAngularPosition(), rig.inputs.drivePositionRad, 0.5);
    assertEquals(
        rig.inputs.drivePositionRad, rig.inputs.odometryDrivePositionsRad[0], "odometry sample");
  }

  @Test
  void negativeVelocityDrivesBackwards() {
    var rig = new Rig(Rotation2d.ZERO);

    rig.io.setDriveVelocity(-20.0);
    rig.run(150);

    assertEquals(-20.0, rig.drivePlant.getAngularVelocity(), 1.0);
    assertTrue(rig.inputs.drivePositionRad < 0.0, "position " + rig.inputs.drivePositionRad);
  }

  @Test
  void openLoopZeroStopsTheWheel() {
    var rig = new Rig(Rotation2d.ZERO);
    rig.io.setDriveVelocity(20.0);
    rig.run(100);

    rig.io.setDriveOpenLoop(0.0);
    rig.run(150);

    assertEquals(0.0, rig.inputs.driveVelocityRadPerSec, 0.5);
    assertEquals(0.0, rig.inputs.driveAppliedVolts, 0.01);
  }

  @Test
  void turnGoesToTheAngleAndStays() {
    var rig = new Rig(Rotation2d.ZERO);

    // 3.1 and -3.1 are next to each other going through 180 degrees, so this crosses the wrap.
    for (double radians : new double[] {Math.PI / 2, -Math.PI / 2, 3.1, -3.1, 0.0}) {
      var target = new Rotation2d(radians);
      rig.io.setTurnPosition(target);
      rig.run(150);

      assertEquals(0.0, rig.inputs.turnPosition.minus(target).getRadians(), 0.03, "at " + radians);
    }
  }

  @Test
  void offsetComesOutOfTheAngle() {
    var rig = new Rig(new Rotation2d(OFFSET_RAD));
    rig.setTurnRotations(0.25);

    rig.io.updateInputs(rig.inputs);

    assertEquals(Math.PI / 2, rig.inputs.turnAbsoluteRad, 1e-3);
    assertEquals(Math.PI / 2 - OFFSET_RAD, rig.inputs.turnPosition.getRadians(), 1e-3);
  }

  @Test
  void turnTargetsIncludeTheOffset() {
    var rig = new Rig(new Rotation2d(OFFSET_RAD));

    rig.io.setTurnPosition(Rotation2d.ZERO);
    rig.run(150);

    assertEquals(0.0, rig.inputs.turnPosition.getRadians(), 0.03);
    assertEquals(OFFSET_RAD, rig.inputs.turnAbsoluteRad, 0.03);
  }
}

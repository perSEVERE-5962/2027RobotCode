package first.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.subsystems.drive.io.FakeModuleIO;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

class ModuleTest {
  private static final double WHEEL_RADIUS_METERS = 0.05;
  private static final double EPSILON = 1e-9;

  private final FakeModuleIO io = new FakeModuleIO();
  private final Module module = new Module(io, "Test", WHEEL_RADIUS_METERS);

  @Test
  void metersPerSecondBecomeWheelRadians() {
    module.periodic();

    module.runSetpoint(new SwerveModuleVelocity(2.0, Rotation2d.ZERO));

    assertEquals(40.0, io.velocityRadPerSec, EPSILON);
  }

  @Test
  void wheelRadiansBecomeMeters() {
    io.positionRad = 10.0;
    module.periodic();

    assertEquals(0.5, module.getPosition().distance, EPSILON);
    assertEquals(0.5, module.getOdometryPositions()[0].distance, EPSILON);
  }

  @Test
  void flipsInsteadOfTurningPast90() {
    module.periodic();

    module.runSetpoint(new SwerveModuleVelocity(1.0, Rotation2d.fromDegrees(180)));

    assertEquals(-20.0, io.velocityRadPerSec, EPSILON);
    assertEquals(0.0, io.angle.getRadians(), EPSILON);
  }

  @Test
  void slowsDownWhileStillTurning() {
    module.periodic();

    module.runSetpoint(new SwerveModuleVelocity(1.0, Rotation2d.fromDegrees(60)));

    // cos(60 degrees) is one half
    assertEquals(10.0, io.velocityRadPerSec, EPSILON);
    assertEquals(60.0, io.angle.getDegrees(), EPSILON);
  }

  @Test
  void stopPutsBothMotorsInNeutral() {
    module.periodic();
    module.runSetpoint(new SwerveModuleVelocity(1.0, Rotation2d.ZERO));

    module.stop();

    assertEquals(0.0, io.velocityRadPerSec, EPSILON);
    assertTrue(io.driveNeutral);
    assertTrue(io.turnNeutral);
  }
}

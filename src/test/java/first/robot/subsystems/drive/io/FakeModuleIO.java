package first.robot.subsystems.drive.io;

import org.wpilib.math.geometry.Rotation2d;

/** A module that does what it's told right away. Tests set and read the public fields. */
public class FakeModuleIO implements ModuleIO {
  public static final double LOOP_SECONDS = 0.02;

  public Rotation2d angle = Rotation2d.ZERO;
  public double absoluteRad;
  public double positionRad;
  public double velocityRadPerSec;
  public boolean driveConnected = true;
  public boolean turnConnected = true;
  // Open loop model: speed = (volts - staticVolts) / voltsPerRadPerSec.
  public double staticVolts;
  public double voltsPerRadPerSec = 1.0;
  public boolean driveNeutral;
  public boolean turnNeutral;
  public double turnVolts;
  // False means no odometry sample this loop, like a controller that hasn't answered yet.
  public boolean hasSample = true;
  private double timestamp;

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    positionRad += velocityRadPerSec * LOOP_SECONDS;
    timestamp += LOOP_SECONDS;

    inputs.driveConnected = driveConnected;
    inputs.drivePositionRad = positionRad;
    // Like ModuleIOTalonFX, a drive that's out reads 0.
    inputs.driveVelocityRadPerSec = driveConnected ? velocityRadPerSec : 0.0;
    inputs.turnConnected = turnConnected;
    inputs.turnPosition = angle;
    inputs.turnAbsoluteRad = absoluteRad;
    inputs.odometryTimestamps = hasSample ? new double[] {timestamp} : new double[0];
    inputs.odometryDrivePositionsRad = hasSample ? new double[] {positionRad} : new double[0];
    inputs.odometryTurnPositions = hasSample ? new Rotation2d[] {angle} : new Rotation2d[0];
  }

  @Override
  public void setDriveOpenLoop(double volts) {
    double pastFriction = Math.max(Math.abs(volts) - staticVolts, 0.0);
    velocityRadPerSec = Math.copySign(pastFriction / voltsPerRadPerSec, volts);
    driveNeutral = volts == 0.0;
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    this.velocityRadPerSec = velocityRadPerSec;
    driveNeutral = false;
  }

  @Override
  public void setTurnOpenLoop(double volts) {
    turnVolts = volts;
    turnNeutral = volts == 0.0;
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    angle = rotation;
    turnNeutral = false;
  }

  public static FakeModuleIO[] four() {
    return new FakeModuleIO[] {
      new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
  }
}

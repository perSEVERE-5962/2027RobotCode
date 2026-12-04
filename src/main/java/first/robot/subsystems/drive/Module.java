package first.robot.subsystems.drive;

import first.robot.subsystems.drive.io.ModuleIO;
import first.robot.subsystems.drive.io.ModuleIOInputsAutoLogged;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** One swerve corner. The IO works in wheel radians and this turns them into meters. */
class Module {
  private final ModuleIO io;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final String name;
  private final String logKey;
  private final double wheelRadiusMeters;
  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[0];

  Module(ModuleIO io, String name, double wheelRadiusMeters) {
    this.io = io;
    this.name = name;
    this.logKey = "Drive/Module" + name;
    this.wheelRadiusMeters = wheelRadiusMeters;
  }

  void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(logKey, inputs);

    // Only use samples that have all three values.
    int samples =
        Math.min(
            inputs.odometryTimestamps.length,
            Math.min(inputs.odometryDrivePositionsRad.length, inputs.odometryTurnPositions.length));
    odometryPositions = new SwerveModulePosition[samples];
    for (int i = 0; i < samples; i++) {
      odometryPositions[i] =
          new SwerveModulePosition(
              inputs.odometryDrivePositionsRad[i] * wheelRadiusMeters,
              inputs.odometryTurnPositions[i]);
    }
  }

  /** Returns what it really asked the motors for, so Drive can log it. */
  SwerveModuleVelocity runSetpoint(SwerveModuleVelocity state) {
    // Spin the wheel backwards instead of turning more than 90 degrees. Then slow the wheel down
    // while it's still pointed the wrong way.
    var setpoint = state.optimize(getAngle()).cosineScale(getAngle());
    io.setDriveVelocity(setpoint.velocity / wheelRadiusMeters);
    io.setTurnPosition(setpoint.angle);
    return setpoint;
  }

  void runCharacterization(double volts) {
    io.setDriveOpenLoop(volts);
    io.setTurnPosition(Rotation2d.ZERO);
  }

  void runSteerCheck(double volts) {
    io.setDriveOpenLoop(0.0);
    io.setTurnOpenLoop(volts);
  }

  double getDriveVelocityRadPerSec() {
    return inputs.driveVelocityRadPerSec;
  }

  void stop() {
    io.setDriveOpenLoop(0.0);
    io.setTurnOpenLoop(0.0);
  }

  String name() {
    return name;
  }

  boolean driveConnected() {
    return inputs.driveConnected;
  }

  boolean turnConnected() {
    return inputs.turnConnected;
  }

  Rotation2d getAngle() {
    return inputs.turnPosition;
  }

  double getAbsoluteAngleRad() {
    return inputs.turnAbsoluteRad;
  }

  SwerveModulePosition getPosition() {
    return new SwerveModulePosition(inputs.drivePositionRad * wheelRadiusMeters, getAngle());
  }

  SwerveModuleVelocity getVelocity() {
    return new SwerveModuleVelocity(inputs.driveVelocityRadPerSec * wheelRadiusMeters, getAngle());
  }

  SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }
}

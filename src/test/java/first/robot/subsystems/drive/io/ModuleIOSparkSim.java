package first.robot.subsystems.drive.io;

import com.revrobotics.sim.SparkAbsoluteEncoderSim;
import com.revrobotics.sim.SparkMaxSim;
import first.robot.config.RobotConfig.ModuleConfig;
import org.littletonrobotics.junction.LoggedRobot;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/**
 * ModuleIOSpark with simulated motors behind it, for tests. It makes the same REVLib calls R2 does,
 * so a wrong unit conversion or a config REVLib won't take shows up on a laptop. It can't check
 * which way the turn encoder counts, because the simulated encoder is set straight from the motor
 * model.
 */
public class ModuleIOSparkSim extends ModuleIOSpark {
  private static final double BATTERY_VOLTS = 12.0;
  // In kg m^2, and neither one has been measured.
  private static final double DRIVE_INERTIA = 0.025;
  private static final double TURN_INERTIA = 0.02;

  private final SparkMaxSim driveSim;
  private final SparkMaxSim turnSim;
  private final SparkAbsoluteEncoderSim turnEncoderSim;
  private final DCMotorSim driveWheel;
  private final DCMotorSim turnModule;

  public ModuleIOSparkSim(ModuleConfig config, double driveGearRatio, double turnGearRatio) {
    super(config, driveGearRatio);

    var driveMotor = DCMotor.getNEO(1);
    var turnMotor = DCMotor.getNeo550(1);
    driveWheel = geared(driveMotor, DRIVE_INERTIA, driveGearRatio);
    turnModule = geared(turnMotor, TURN_INERTIA, turnGearRatio);
    driveSim = new SparkMaxSim(driveSpark, driveMotor);
    turnSim = new SparkMaxSim(turnSpark, turnMotor);
    turnEncoderSim = turnSim.getAbsoluteEncoderSim();
  }

  private static DCMotorSim geared(DCMotor motor, double inertiaKgM2, double gearRatio) {
    return new DCMotorSim(
        Models.singleJointedArmFromPhysicalConstants(motor, inertiaKgM2, gearRatio), motor);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    double dt = LoggedRobot.defaultPeriodSecs;
    driveWheel.setInputVoltage(driveSim.getAppliedOutput() * BATTERY_VOLTS);
    turnModule.setInputVoltage(turnSim.getAppliedOutput() * BATTERY_VOLTS);
    driveWheel.update(dt);
    turnModule.update(dt);

    // The SPARK sims take RPM at the sensor. The drive sensor is on the motor. The turn sensor
    // is the absolute encoder on the module, after the gearbox.
    driveSim.iterate(toRpm(driveWheel.getAngularVelocity()) * driveGearRatio, BATTERY_VOLTS, dt);
    turnSim.iterate(toRpm(turnModule.getAngularVelocity()), BATTERY_VOLTS, dt);
    setTurnRotations(turnSim.getPosition());

    super.updateInputs(inputs);
  }

  /** Sets the drive encoder's count, like a SPARK that stayed powered through a code restart. */
  void setDriveRotations(double rotations) {
    driveSim.setPosition(rotations);
  }

  /** Sets the module angle the absolute encoder reads, wrapped to 0 to 1 like the real one. */
  void setTurnRotations(double rotations) {
    double wrapped = rotations - Math.floor(rotations);
    turnSim.setPosition(wrapped);
    turnEncoderSim.setPosition(wrapped);
  }

  double wheelRadPerSec() {
    return driveWheel.getAngularVelocity();
  }

  double wheelRad() {
    return driveWheel.getAngularPosition();
  }

  double turnRadPerSec() {
    return turnModule.getAngularVelocity();
  }

  private static double toRpm(double radPerSec) {
    return radPerSec * 60.0 / Math.TAU;
  }
}

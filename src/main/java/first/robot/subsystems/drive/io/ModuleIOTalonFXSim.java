package first.robot.subsystems.drive.io;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import first.robot.config.RobotConfig.ModuleConfig;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/**
 * ModuleIOTalonFX on CTRE's simulated Talons and CANcoder. It can't check which way the real turn
 * motor and CANcoder count.
 */
public class ModuleIOTalonFXSim extends ModuleIOTalonFX {
  private static final double BATTERY_VOLTS = 12.0;
  // Both inertias are guesses, in kg m^2.
  private static final double DRIVE_INERTIA = 0.025;
  private static final double TURN_INERTIA = 0.02;

  private final TalonFXSimState driveSim;
  private final TalonFXSimState turnSim;
  private final CANcoderSimState encoderSim;
  private final DCMotorSim driveWheel;
  private final DCMotorSim turnModule;
  private final double turnGearRatio;
  private double lastUpdateSeconds = Utils.getMonotonicTimeSeconds();

  public ModuleIOTalonFXSim(ModuleConfig config, double driveGearRatio, double turnGearRatio) {
    super(config, driveGearRatio);
    this.turnGearRatio = turnGearRatio;

    driveWheel = geared(DCMotor.getKrakenX60(1), DRIVE_INERTIA, driveGearRatio);
    turnModule = geared(DCMotor.getKrakenX44(1), TURN_INERTIA, turnGearRatio);
    driveSim = driveTalon.getSimState();
    turnSim = turnTalon.getSimState();
    encoderSim = encoder.getSimState();
    turnSim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
    // The simulated turn motor and encoder face whichever way the real ones are set to. Flipping
    // a direction after the on-blocks check would turn sim into a runaway otherwise.
    if (TURN_MOTOR_DIRECTION == InvertedValue.Clockwise_Positive) {
      turnSim.Orientation = ChassisReference.Clockwise_Positive;
    }
    if (ENCODER_DIRECTION == SensorDirectionValue.Clockwise_Positive) {
      encoderSim.Orientation = ChassisReference.Clockwise_Positive;
    }
  }

  // Models the output side of a gearbox, so its angles are wheel and module radians.
  private static DCMotorSim geared(DCMotor motor, double inertiaKgM2, double gearRatio) {
    return new DCMotorSim(
        Models.singleJointedArmFromPhysicalConstants(motor, inertiaKgM2, gearRatio), motor);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    // CTRE's simulated devices run on the real clock, not once per robot loop. The motor models
    // have to move by the same amount of time, or the Talon's own control loop sees the wrong
    // speed.
    double now = Utils.getMonotonicTimeSeconds();
    double dt = now - lastUpdateSeconds;
    lastUpdateSeconds = now;

    driveSim.setSupplyVoltage(BATTERY_VOLTS);
    turnSim.setSupplyVoltage(BATTERY_VOLTS);
    encoderSim.setSupplyVoltage(BATTERY_VOLTS);

    driveWheel.setInputVoltage(driveSim.getMotorVoltage());
    turnModule.setInputVoltage(turnSim.getMotorVoltage());
    driveWheel.update(dt);
    turnModule.update(dt);

    // The Talon sims take the motor's own rotations. The CANcoder takes the module's.
    driveSim.setRawRotorPosition(toRotations(driveWheel.getAngularPosition()) * driveGearRatio);
    driveSim.setRotorVelocity(toRotations(driveWheel.getAngularVelocity()) * driveGearRatio);
    double moduleRotations = toRotations(turnModule.getAngularPosition());
    double moduleRotationsPerSec = toRotations(turnModule.getAngularVelocity());
    turnSim.setRawRotorPosition(moduleRotations * turnGearRatio);
    turnSim.setRotorVelocity(moduleRotationsPerSec * turnGearRatio);
    encoderSim.setRawPosition(moduleRotations);
    encoderSim.setVelocity(moduleRotationsPerSec);

    super.updateInputs(inputs);
  }

  /** Sets how far the model's wheel has turned, for a test that rebuilds the IO mid-run. */
  void setWheelRad(double radians) {
    driveWheel.setState(radians, 0.0);
  }

  /** Puts the module at an angle, like turning the wheel by hand. */
  void setTurnRotations(double rotations) {
    turnModule.setState(rotations * Math.TAU, 0.0);
  }

  /** Wheel speed straight from the motor model, not through the Talon. */
  double wheelRadPerSec() {
    return driveWheel.getAngularVelocity();
  }

  double wheelRad() {
    return driveWheel.getAngularPosition();
  }

  private static double toRotations(double radians) {
    return radians / Math.TAU;
  }
}

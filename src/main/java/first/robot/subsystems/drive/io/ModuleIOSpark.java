package first.robot.subsystems.drive.io;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.config.RobotConfig.ModuleConfig;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;

/**
 * R2's swerve module: a SPARK MAX on the drive motor, a SPARK MAX on the turn motor, and the
 * module's absolute encoder plugged into the turn SPARK.
 *
 * <p>REVLib uses motor rotations and RPM. The gear ratio math to and from wheel radians is here.
 */
public class ModuleIOSpark implements ModuleIO, AutoCloseable {
  // Starting values. None of these are tuned on R2 yet (#52).
  private static final int DRIVE_CURRENT_LIMIT_AMPS = 40;
  private static final int TURN_CURRENT_LIMIT_AMPS = 20;
  // Volts per motor RPM. WPILib's DCMotor.getNEO puts a NEO's free speed at 5676 RPM on 12 volts.
  // FeedforwardCharacterization prints kV per wheel rad/s. Times 2 pi, divided by 60 and by the
  // drive gear ratio, it goes here.
  private static final double DRIVE_KV = 12.0 / 5676.0;
  // Output (-1 to 1) per RPM of error.
  private static final double DRIVE_P = 0.0002;
  // Output (-1 to 1) per rotation of error. This is full output at 60 degrees off.
  private static final double TURN_P = 6.0;

  private static final int CONFIGURE_ATTEMPTS = 5;

  final SparkMax driveSpark;
  final SparkMax turnSpark;
  private final RelativeEncoder driveEncoder;
  private final AbsoluteEncoder turnEncoder;
  private final SparkClosedLoopController driveController;
  private final SparkClosedLoopController turnController;
  private final Rotation2d absoluteEncoderOffset;
  final double driveGearRatio;
  private final boolean configured;
  // Drive position counts from the encoder's first answer, so a SPARK that stayed powered
  // through a code restart doesn't look like the wheel jumped. NaN until that answer.
  private double firstDriveRotations = Double.NaN;

  public ModuleIOSpark(ModuleConfig config, double driveGearRatio) {
    this.driveGearRatio = driveGearRatio;
    absoluteEncoderOffset = config.absoluteEncoderOffset();

    CANPort bus = CANPort.values()[config.busId()];
    driveSpark = new SparkMax(bus, config.driveCanId(), MotorType.kBrushless);
    turnSpark = new SparkMax(bus, config.turnCanId(), MotorType.kBrushless);
    driveEncoder = driveSpark.getEncoder();
    turnEncoder = turnSpark.getAbsoluteEncoder();
    driveController = driveSpark.getClosedLoopController();
    turnController = turnSpark.getClosedLoopController();

    var driveConfig = new SparkMaxConfig();
    driveConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(DRIVE_CURRENT_LIMIT_AMPS)
        .inverted(config.driveInverted());
    driveConfig.closedLoop.p(DRIVE_P);
    driveConfig.closedLoop.feedForward.kV(DRIVE_KV);

    var turnConfig = new SparkMaxConfig();
    turnConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(TURN_CURRENT_LIMIT_AMPS);
    // Not checked on R2 yet (#50). If it's wrong, the encoder counts the opposite way from the
    // motor and the wheel spins away from its target.
    turnConfig.absoluteEncoder.inverted(true);
    turnConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .p(TURN_P)
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(0.0, 1.0);

    boolean driveConfigured = configure(driveSpark, driveConfig);
    boolean turnConfigured = configure(turnSpark, turnConfig);
    configured = driveConfigured && turnConfigured;
  }

  private static boolean configure(SparkMax spark, SparkMaxConfig config) {
    for (int attempt = 0; attempt < CONFIGURE_ATTEMPTS; attempt++) {
      if (spark.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
          == REVLibError.kOk) {
        return true;
      }
    }
    DriverStationErrors.reportError(
        "SPARK " + spark.getDeviceId() + " didn't take its config, so its module is off.", false);
    return false;
  }

  // REVLib won't open the same CAN id twice, so tests have to close what they open.
  @Override
  public void close() {
    driveSpark.close();
    turnSpark.close();
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    var busVoltage = driveSpark.getBusVoltage();
    var driveRotations = driveEncoder.getPosition();
    var driveVelocity = driveEncoder.getVelocity();
    // A SPARK that missed its config counts as disconnected. Its current limit could be anything.
    // So does one whose speed stopped coming in, since a missing speed reads 0.
    inputs.driveConnected = configured && busVoltage.isValid() && driveVelocity.isValid();
    if (driveRotations.isValid()) {
      if (Double.isNaN(firstDriveRotations)) {
        firstDriveRotations = driveRotations.get();
      }
      inputs.drivePositionRad =
          (driveRotations.get() - firstDriveRotations) * Math.TAU / driveGearRatio;
    }
    inputs.driveVelocityRadPerSec = driveVelocity.get(0.0) * Math.TAU / 60.0 / driveGearRatio;
    inputs.driveAppliedVolts = driveSpark.getAppliedOutput().get(0.0) * busVoltage.get(0.0);
    inputs.driveCurrentAmps = driveSpark.getOutputCurrent().get(0.0);

    var turnRotations = turnEncoder.getPosition();
    inputs.turnConnected = configured && turnRotations.isValid();
    if (turnRotations.isValid()) {
      inputs.turnAbsoluteRad = turnRotations.get() * Math.TAU;
      inputs.turnPosition = new Rotation2d(inputs.turnAbsoluteRad).minus(absoluteEncoderOffset);
    }
    inputs.turnVelocityRadPerSec = turnEncoder.getVelocity().get(0.0) * Math.TAU / 60.0;
    inputs.turnAppliedVolts =
        turnSpark.getAppliedOutput().get(0.0) * turnSpark.getBusVoltage().get(0.0);
    inputs.turnCurrentAmps = turnSpark.getOutputCurrent().get(0.0);

    inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
    inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
    inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
  }

  @Override
  public void setDriveOpenLoop(double volts) {
    if (configured) {
      driveSpark.setVoltage(volts);
    }
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    if (configured) {
      double motorRpm = velocityRadPerSec * driveGearRatio * 60.0 / Math.TAU;
      driveController.setSetpoint(motorRpm, ControlType.kVelocity);
    }
  }

  @Override
  public void setTurnOpenLoop(double volts) {
    if (configured) {
      turnSpark.setVoltage(volts);
    }
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    if (configured) {
      turnController.setSetpoint(
          rotation.plus(absoluteEncoderOffset).getRotations(), ControlType.kPosition);
    }
  }
}

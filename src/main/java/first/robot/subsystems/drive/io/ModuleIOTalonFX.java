package first.robot.subsystems.drive.io;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import first.robot.config.RobotConfig.ModuleConfig;
import java.util.function.Supplier;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * The comp bot's swerve module. Drive is a Kraken X60 and turn is a Kraken X44, with a CANcoder
 * that the turn Talon reads for its position loop.
 *
 * <p>Phoenix positions and speeds are in rotations, and Module gets them in radians.
 */
public class ModuleIOTalonFX implements ModuleIO {
  // The drive numbers are Phoenix's defaults, written out so they can't change under us: supply
  // can pull 70 A for a second, then it's held to 40. The turn number is the one CTRE's swerve
  // generator uses.
  // The drive stator limit should be the current where the wheels slip on carpet, which hasn't
  // been measured.
  private static final double DRIVE_STATOR_LIMIT_AMPS = 120.0;
  private static final double DRIVE_SUPPLY_LIMIT_AMPS = 70.0;
  private static final double DRIVE_SUPPLY_LOWER_LIMIT_AMPS = 40.0;
  private static final double DRIVE_SUPPLY_LOWER_TIME_SECONDS = 1.0;
  private static final double TURN_STATOR_LIMIT_AMPS = 60.0;

  // Untuned starting gains.
  // Volts per motor rotation per second. 6065 RPM is a Kraken X60's free speed at 12 volts
  // without FOC, from WPILib's DCMotor. FeedforwardCharacterization prints kV per wheel rad/s,
  // and that times 2 pi divided by the drive gear ratio goes here.
  private static final double DRIVE_KV = 12.0 / (6065.0 / 60.0);
  // Volts per motor rotation per second of error.
  private static final double DRIVE_P = 0.1;
  // Volts per module rotation of error. This is 12 volts at 60 degrees off.
  private static final double TURN_P = 72.0;

  // Neither direction is checked on the real modules, and sim can't check them. Turning a module
  // counterclockwise by hand, looking down at it, has to make its angle go up. If it goes down,
  // flip ENCODER_DIRECTION. After that a small positive voltage on the turn motor has to make
  // the angle go up again. If it goes down, flip TURN_MOTOR_DIRECTION, or the wheel spins away
  // from its target.
  static final SensorDirectionValue ENCODER_DIRECTION =
      SensorDirectionValue.CounterClockwise_Positive;
  static final InvertedValue TURN_MOTOR_DIRECTION = InvertedValue.CounterClockwise_Positive;

  private static final int CONFIGURE_ATTEMPTS = 5;

  final TalonFX driveTalon;
  final TalonFX turnTalon;
  final CANcoder encoder;
  private final Rotation2d absoluteEncoderOffset;
  final double driveGearRatio;
  private final boolean configured;

  private final StatusSignal<Angle> drivePosition;
  private final StatusSignal<AngularVelocity> driveVelocity;
  private final StatusSignal<Voltage> driveVolts;
  private final StatusSignal<Current> driveCurrent;
  private final StatusSignal<Voltage> turnVolts;
  private final StatusSignal<Current> turnCurrent;
  private final StatusSignal<Angle> turnAbsolute;
  private final StatusSignal<AngularVelocity> turnVelocity;

  // FOC is off so DRIVE_KV is right with or without a Phoenix Pro license. With FOC, WPILib's
  // DCMotor puts the X60 at 5785 RPM.
  private final VoltageOut driveVoltsRequest = new VoltageOut(0.0).withEnableFOC(false);
  private final VoltageOut turnVoltsRequest = new VoltageOut(0.0).withEnableFOC(false);
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0).withEnableFOC(false);
  private final PositionVoltage positionRequest = new PositionVoltage(0.0).withEnableFOC(false);

  // First drive count, NaN until the Talon answers. Same idea as in ModuleIOSpark.
  private double firstDriveRotations = Double.NaN;
  private double lastDriveRotations;
  // The time the drive Talon said it rebooted. NaN once a position from after the reboot comes in.
  private double resetSeenAt = Double.NaN;

  public ModuleIOTalonFX(ModuleConfig config, double driveGearRatio) {
    this.driveGearRatio = driveGearRatio;
    absoluteEncoderOffset = config.absoluteEncoderOffset();
    int encoderCanId =
        config
            .encoderCanId()
            .orElseThrow(() -> new IllegalArgumentException(config.name() + " has no CANcoder id"));

    var bus = new CANBus(CANPort.values()[config.busId()]);
    driveTalon = new TalonFX(config.driveCanId(), bus);
    turnTalon = new TalonFX(config.turnCanId(), bus);
    encoder = new CANcoder(encoderCanId, bus);

    var driveConfig = new TalonFXConfiguration();
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.MotorOutput.Inverted =
        config.driveInverted()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    driveConfig.CurrentLimits.StatorCurrentLimit = DRIVE_STATOR_LIMIT_AMPS;
    driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    driveConfig.CurrentLimits.SupplyCurrentLimit = DRIVE_SUPPLY_LIMIT_AMPS;
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.CurrentLimits.SupplyCurrentLowerLimit = DRIVE_SUPPLY_LOWER_LIMIT_AMPS;
    driveConfig.CurrentLimits.SupplyCurrentLowerTime = DRIVE_SUPPLY_LOWER_TIME_SECONDS;
    driveConfig.Slot0.kP = DRIVE_P;
    driveConfig.Slot0.kV = DRIVE_KV;

    var turnConfig = new TalonFXConfiguration();
    turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    turnConfig.MotorOutput.Inverted = TURN_MOTOR_DIRECTION;
    turnConfig.CurrentLimits.StatorCurrentLimit = TURN_STATOR_LIMIT_AMPS;
    turnConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    turnConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    turnConfig.Feedback.FeedbackRemoteSensorID = encoderCanId;
    // Wrapping lets the loop take the short way around.
    turnConfig.ClosedLoopGeneral.ContinuousWrap = true;
    turnConfig.Slot0.kP = TURN_P;

    // A fresh CANcoderConfiguration has no magnet offset, so applying it clears one somebody
    // saved from Tuner. The offset comes from the robot config and is taken out in this class.
    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.SensorDirection = ENCODER_DIRECTION;
    boolean encoderConfigured =
        configure("CANcoder " + encoderCanId, () -> encoder.getConfigurator().apply(encoderConfig));
    boolean driveConfigured =
        configure(
            "Talon " + config.driveCanId(), () -> driveTalon.getConfigurator().apply(driveConfig));
    boolean turnConfigured =
        configure(
            "Talon " + config.turnCanId(), () -> turnTalon.getConfigurator().apply(turnConfig));
    configured = encoderConfigured && driveConfigured && turnConfigured;

    drivePosition = driveTalon.getPosition(false);
    driveVelocity = driveTalon.getVelocity(false);
    driveVolts = driveTalon.getMotorVoltage(false);
    driveCurrent = driveTalon.getStatorCurrent(false);
    turnVolts = turnTalon.getMotorVoltage(false);
    turnCurrent = turnTalon.getStatorCurrent(false);
    turnAbsolute = encoder.getAbsolutePosition(false);
    turnVelocity = encoder.getVelocity(false);
    // On a CAN 2.0 bus Phoenix only sends the currents 4 times a second unless it's asked.
    BaseStatusSignal.setUpdateFrequencyForAll(50.0, driveCurrent, turnCurrent);
  }

  private static boolean configure(String device, Supplier<StatusCode> apply) {
    for (int attempt = 0; attempt < CONFIGURE_ATTEMPTS; attempt++) {
      if (apply.get().isOK()) {
        return true;
      }
    }
    DriverStationErrors.reportError(
        device + " didn't take its config, so its module is off.", false);
    return false;
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    // The first argument turns off Phoenix's own error for a missing signal. Drive's swerve
    // motor alert already names the module. A warning, like a late frame, still comes with
    // data, so only an error counts as not answering.
    boolean driveAnswered =
        !BaseStatusSignal.refreshAll(false, drivePosition, driveVelocity, driveVolts, driveCurrent)
            .isError();
    boolean turnAnswered = !BaseStatusSignal.refreshAll(false, turnVolts, turnCurrent).isError();
    boolean encoderAnswered =
        !BaseStatusSignal.refreshAll(false, turnAbsolute, turnVelocity).isError();

    // Missed configs show up as disconnected too, since the gains and limits are unknown.
    inputs.driveConnected = configured && driveAnswered;
    // A missed reading keeps the last position.
    if (driveAnswered) {
      double rotations = drivePosition.getValueAsDouble();
      if (Double.isNaN(firstDriveRotations)) {
        firstDriveRotations = rotations;
        // The first check can report a reboot from before this code started. That one needs no
        // fixing, so it gets cleared here.
        driveTalon.hasResetOccurred();
      } else {
        if (driveTalon.hasResetOccurred()) {
          resetSeenAt = Utils.getCurrentTimeSeconds();
        }
        if (!Double.isNaN(resetSeenAt)) {
          if (drivePosition.getAllTimestamps().getSystemTimestamp().getTime() > resetSeenAt) {
            // A Talon that reboots starts its count over, so move the zero to keep the position.
            firstDriveRotations += rotations - lastDriveRotations;
            resetSeenAt = Double.NaN;
          } else {
            // The reboot flag can come in before the first position from after the reboot, so the
            // last position holds until a newer one shows up.
            rotations = lastDriveRotations;
          }
        }
      }
      lastDriveRotations = rotations;
      inputs.drivePositionRad = (rotations - firstDriveRotations) * Math.TAU / driveGearRatio;
    }
    inputs.driveVelocityRadPerSec =
        driveAnswered ? driveVelocity.getValueAsDouble() * Math.TAU / driveGearRatio : 0.0;
    inputs.driveAppliedVolts = driveAnswered ? driveVolts.getValueAsDouble() : 0.0;
    inputs.driveCurrentAmps = driveAnswered ? driveCurrent.getValueAsDouble() : 0.0;

    inputs.turnConnected = configured && turnAnswered && encoderAnswered;
    if (encoderAnswered) {
      inputs.turnAbsoluteRad = turnAbsolute.getValueAsDouble() * Math.TAU;
      inputs.turnPosition = new Rotation2d(inputs.turnAbsoluteRad).minus(absoluteEncoderOffset);
    }
    inputs.turnVelocityRadPerSec =
        encoderAnswered ? turnVelocity.getValueAsDouble() * Math.TAU : 0.0;
    inputs.turnAppliedVolts = turnAnswered ? turnVolts.getValueAsDouble() : 0.0;
    inputs.turnCurrentAmps = turnAnswered ? turnCurrent.getValueAsDouble() : 0.0;

    inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
    inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
    inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
  }

  @Override
  public void setDriveOpenLoop(double volts) {
    if (configured) {
      driveTalon.setControl(driveVoltsRequest.withOutput(volts));
    }
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    if (configured) {
      double motorRotationsPerSec = velocityRadPerSec * driveGearRatio / Math.TAU;
      driveTalon.setControl(velocityRequest.withVelocity(motorRotationsPerSec));
    }
  }

  @Override
  public void setTurnOpenLoop(double volts) {
    if (configured) {
      turnTalon.setControl(turnVoltsRequest.withOutput(volts));
    }
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    if (configured) {
      turnTalon.setControl(
          positionRequest.withPosition(rotation.plus(absoluteEncoderOffset).getRotations()));
    }
  }
}

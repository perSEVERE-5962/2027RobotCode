package first.robot.config;

import first.robot.Controller;
import first.robot.RobotIdentity;
import java.util.List;
import java.util.OptionalInt;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.util.Units;

/**
 * All the numbers that change between robots. Built once from the identity and passed down by
 * constructor so nothing else has to check which robot it is on.
 */
public record RobotConfig(DriveConfig drive, SpeedCaps caps, List<CameraConfig> cameras) {

  public RobotConfig {
    cameras = List.copyOf(cameras);
  }

  // encoderCanId is empty on R2 because the steer controller reads the absolute encoder itself.
  // The comp modules get their own CANcoders.
  public record ModuleConfig(
      String name,
      int busId,
      int driveCanId,
      int turnCanId,
      OptionalInt encoderCanId,
      Rotation2d absoluteEncoderOffset,
      boolean driveInverted,
      Translation2d location) {}

  public record DriveConfig(
      List<ModuleConfig> modules,
      int gyroBusId,
      int gyroCanId,
      double wheelRadiusMeters,
      double driveGearRatio,
      double turnGearRatio) {

    // Copy so nobody can change the modules after the kinematics are built from them.
    public DriveConfig {
      modules = List.copyOf(modules);
    }

    // Module order everywhere else comes from this list.
    public SwerveDriveKinematics kinematics() {
      return new SwerveDriveKinematics(
          modules.stream().map(ModuleConfig::location).toArray(Translation2d[]::new));
    }
  }

  // One AprilTag camera. The name has to match the camera's name in PhotonVision, and the
  // transform is from the center of the robot on the floor to the lens.
  public record CameraConfig(String name, Transform3d robotToCamera) {}

  // Rough speed limits. Teleop gets a lower cap than the max.
  public record SpeedCaps(
      double maxSpeedMetersPerSec, double teleopMetersPerSec, double maxAngularRadPerSec) {}

  // Sim uses the comp config so it tests the numbers the real robot will run.
  public static RobotConfig forIdentity(RobotIdentity identity) {
    return forIdentity(identity, Controller.SYSTEMCORE);
  }

  public static RobotConfig forIdentity(RobotIdentity identity, Controller controller) {
    int bus = controller == Controller.PI_5 ? PI_BUS : BUS;
    return switch (identity) {
      case PRACTICE_BOT -> build(R2, bus);
      case COMP_BOT, SIM -> build(COMP, bus);
    };
  }

  // Every module sits halfTrackMeters out from the center in x and in y. offsets go front left,
  // front right, back left, back right, the order Utility, A prints them in.
  private record Chassis(
      double halfTrackMeters,
      double wheelRadiusMeters,
      double driveGearRatio,
      double turnGearRatio,
      boolean separateEncoder,
      List<Rotation2d> offsets,
      boolean driveInverted) {}

  private static final List<Rotation2d> NO_OFFSETS =
      List.of(Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO);

  // All guesses until R2 gets measured (#52). Its offsets haven't been captured either (#49).
  private static final Chassis R2 = new Chassis(0.3, 0.0508, 6.75, 12.8, false, NO_OFFSETS, false);

  // The comp chassis is a 27 by 27 inch frame on SDS MK5n modules, Kraken X60 drive and Kraken
  // X44 steer. SDS puts the steering axis 2.625 in from each outside edge of the module, so the
  // half track is 27 / 2 - 2.625 = 10.875 in. The wheel is 4 in across.
  // Steering is 287 to 11. Drive assumes the 14 tooth pinion, 54/14 * 25/32 * 30/15, which SDS
  // lists as 6.03. A 12 tooth pinion is 7.03 and a 16 tooth is 5.27. Nothing here has been checked
  // on the real chassis yet, including the pinion and the wheel spacing.
  private static final Chassis COMP =
      new Chassis(
          Units.inchesToMeters(27.0 / 2.0 - 2.625),
          Units.inchesToMeters(2.0),
          (54.0 / 14.0) * (25.0 / 32.0) * (30.0 / 15.0),
          287.0 / 11.0,
          true,
          // Zeros until they're captured with Utility, A
          List.of(
              new Rotation2d(0.0), // FrontLeft
              new Rotation2d(0.0), // FrontRight
              new Rotation2d(0.0), // BackLeft
              new Rotation2d(0.0)), // BackRight
          // Flip it if every wheel spins backward on blocks
          false);

  // One decade of CAN ids per corner: x0 drive, x1 steer, and x2 the CANcoder on the comp bot.
  private static final int FRONT_LEFT = 10;
  private static final int FRONT_RIGHT = 20;
  private static final int BACK_LEFT = 30;
  private static final int BACK_RIGHT = 40;

  // Swerve and its gyro get can_s2. In the stock SystemCore config.txt it's the only bus that
  // doesn't share its SPI link with another bus. can_s0 is the PDH and the robot level sensors.
  private static final int GYRO_CAN_ID = 50;
  // An index into CANPort.values(). CAN_S0 to CAN_S4 are its first five values, in order.
  private static final int BUS = 2;
  // A Pi 5 only has can_s0 and can_s1. The drive goes on can_s0, the CAN HAT's first channel.
  private static final int PI_BUS = 0;

  private static RobotConfig build(Chassis chassis, int bus) {
    double half = chassis.halfTrackMeters();
    var offsets = chassis.offsets();
    return new RobotConfig(
        new DriveConfig(
            List.of(
                corner("FrontLeft", FRONT_LEFT, offsets.get(0), chassis, bus, half, half),
                corner("FrontRight", FRONT_RIGHT, offsets.get(1), chassis, bus, half, -half),
                corner("BackLeft", BACK_LEFT, offsets.get(2), chassis, bus, -half, half),
                corner("BackRight", BACK_RIGHT, offsets.get(3), chassis, bus, -half, -half)),
            bus,
            GYRO_CAN_ID,
            chassis.wheelRadiusMeters(),
            chassis.driveGearRatio(),
            chassis.turnGearRatio()),
        new SpeedCaps(4.0, 3.0, 3.0),
        // No cameras on either robot. Each camera gets a CameraConfig here once it's mounted.
        List.of());
  }

  private static ModuleConfig corner(
      String name, int decade, Rotation2d offset, Chassis chassis, int bus, double x, double y) {
    return new ModuleConfig(
        name,
        bus,
        decade,
        decade + 1,
        chassis.separateEncoder() ? OptionalInt.of(decade + 2) : OptionalInt.empty(),
        offset,
        chassis.driveInverted(),
        new Translation2d(x, y));
  }
}

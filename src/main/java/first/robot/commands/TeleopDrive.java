package first.robot.commands;

import first.robot.config.RobotConfig.SpeedCaps;
import first.robot.subsystems.drive.Drive;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

public final class TeleopDrive {
  static final double DEADBAND = 0.1;

  private TeleopDrive() {}

  /**
   * The stick values go from -1 to 1 with WPILib's signs: forward, left and counterclockwise are
   * positive. Field-relative is the default, and forward means away from our alliance wall.
   */
  public static Command create(
      Drive drive,
      SpeedCaps caps,
      DoubleSupplier forward,
      DoubleSupplier left,
      DoubleSupplier turn,
      BooleanSupplier robotRelative) {
    return drive
        .runRepeatedly(
            () -> {
              var velocities =
                  scale(forward.getAsDouble(), left.getAsDouble(), turn.getAsDouble(), caps);
              if (!robotRelative.getAsBoolean()) {
                velocities = velocities.toRobotRelative(drive.getRotation().minus(driverForward()));
              }
              drive.runVelocity(velocities);
            })
        .named("Teleop Drive");
  }

  /**
   * Tells the pose the robot is facing away from the driver right now. Without a pose from auto or
   * vision, field-relative driving is only right after this.
   */
  public static Command zeroHeading(Drive drive) {
    return Command.noRequirements(
            coroutine ->
                drive.setPose(new Pose2d(drive.getPose().getTranslation(), driverForward())))
        .named("Zero Heading");
  }

  static ChassisVelocities scale(double forward, double left, double turn, SpeedCaps caps) {
    // Using the stick's distance from center gives a diagonal the same deadband and top speed as
    // a straight push. A gamepad's corner reads past 1, so cap it.
    double distance = Math.min(Math.hypot(forward, left), 1.0);
    // Squaring gives finer control at low speed.
    double speed = Math.pow(MathUtil.applyDeadband(distance, DEADBAND), 2);
    double direction = Math.atan2(left, forward);
    double turnRate = MathUtil.copyDirectionPow(MathUtil.applyDeadband(turn, DEADBAND), 2);

    return new ChassisVelocities(
        speed * Math.cos(direction) * caps.teleopMetersPerSec(),
        speed * Math.sin(direction) * caps.teleopMetersPerSec(),
        turnRate * caps.maxAngularRadPerSec());
  }

  // Field +x points away from the blue wall. A red driver's forward is field -x.
  private static Rotation2d driverForward() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED
        ? Rotation2d.PI
        : Rotation2d.ZERO;
  }
}

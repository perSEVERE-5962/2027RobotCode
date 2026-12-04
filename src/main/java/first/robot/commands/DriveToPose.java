package first.robot.commands;

import first.robot.config.RobotConfig.SpeedCaps;
import first.robot.subsystems.drive.Drive;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Drives in a straight line to a spot on the field, turning to the goal heading on the way. */
public final class DriveToPose {
  // Starting gains that haven't been tried on a robot. Meters per second for each meter of
  // error, and radians per second for each radian.
  static final double TRANSLATION_P = 3.0;
  static final double HEADING_P = 4.0;
  static final double POSITION_TOLERANCE_METERS = 0.05;
  static final double HEADING_TOLERANCE_RAD = Math.toRadians(3.0);

  private DriveToPose() {}

  /** The target is read once, at the start, so it can depend on where the robot is then. */
  public static Command create(
      Drive drive, SpeedCaps caps, Supplier<Pose2d> target, double timeoutSeconds) {
    return drive
        .run(
            coroutine -> {
              Pose2d goal = target.get();
              Logger.recordOutput("DriveToPose/Goal", goal);

              // By the clock, not a loop count. After a late loop LoggedRobot starts the next one
              // right away and skips the ones it missed, so counting loops would run long.
              long startNs = Logger.getTimestamp();
              long timeoutNs = Math.round(timeoutSeconds * 1e9);
              while (Logger.getTimestamp() - startNs < timeoutNs) {
                Pose2d pose = drive.getPose();
                if (isAt(pose, goal)) {
                  break;
                }
                var toGoal = goal.getTranslation().minus(pose.getTranslation());
                double vx = TRANSLATION_P * toGoal.getX();
                double vy = TRANSLATION_P * toGoal.getY();
                // Scale x and y by the same amount so it still heads straight for the target.
                double speed = Math.hypot(vx, vy);
                if (speed > caps.teleopMetersPerSec()) {
                  vx *= caps.teleopMetersPerSec() / speed;
                  vy *= caps.teleopMetersPerSec() / speed;
                }
                // Rotation2d.minus gives the short way around.
                double omega =
                    Math.clamp(
                        HEADING_P * goal.getRotation().minus(pose.getRotation()).getRadians(),
                        -caps.maxAngularRadPerSec(),
                        caps.maxAngularRadPerSec());
                drive.runVelocity(
                    new ChassisVelocities(vx, vy, omega).toRobotRelative(pose.getRotation()));
                coroutine.yield();
              }
            })
        .whenExited(drive::stop)
        .named("Drive To Pose");
  }

  static boolean isAt(Pose2d pose, Pose2d goal) {
    return pose.getTranslation().getDistance(goal.getTranslation()) <= POSITION_TOLERANCE_METERS
        && Math.abs(pose.getRotation().minus(goal.getRotation()).getRadians())
            <= HEADING_TOLERANCE_RAD;
  }
}

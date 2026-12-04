package first.robot.subsystems.drive.io;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.Pigeon2;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/** Both robots have a Pigeon 2, at the bus and id in the robot config. */
public class GyroIOPigeon2 implements GyroIO {
  final Pigeon2 pigeon;
  private final StatusSignal<Angle> yaw;
  private final StatusSignal<AngularVelocity> yawVelocity;
  private boolean answeredOnce;
  // The time the Pigeon said it rebooted. NaN once a yaw from after the reboot comes in.
  private double resetSeenAt = Double.NaN;

  public GyroIOPigeon2(int busId, int canId) {
    pigeon = new Pigeon2(canId, new CANBus(CANPort.values()[busId]));
    yaw = pigeon.getYaw(false);
    yawVelocity = pigeon.getAngularVelocityZWorld(false);
    // Phoenix sends this one 10 times a second on a CAN 2.0 bus unless it's asked for more.
    yawVelocity.setUpdateFrequency(50.0);
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    boolean answered = !BaseStatusSignal.refreshAll(false, yaw, yawVelocity).isError();
    boolean resetNow = false;
    if (!answeredOnce) {
      if (answered) {
        answeredOnce = true;
        // The first check can report a reboot from before this code started, same as in
        // ModuleIOTalonFX.
        pigeon.hasResetOccurred();
      }
    } else if (pigeon.hasResetOccurred()) {
      resetSeenAt = Utils.getCurrentTimeSeconds();
      resetNow = true;
    }
    if (!resetNow
        && !Double.isNaN(resetSeenAt)
        && yaw.getAllTimestamps().getSystemTimestamp().getTime() > resetSeenAt) {
      resetSeenAt = Double.NaN;
    }
    // An error counts as disconnected, same as in ModuleIOTalonFX, and so does a reboot until a yaw
    // from after it comes in. Drive ignores the yaw while the Pigeon is out and lines it back up
    // with the wheels' heading when it returns, so the heading doesn't jump.
    inputs.connected = answered && Double.isNaN(resetSeenAt);
    inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
    inputs.yawVelocityRadPerSec = Math.toRadians(yawVelocity.getValueAsDouble());
  }
}

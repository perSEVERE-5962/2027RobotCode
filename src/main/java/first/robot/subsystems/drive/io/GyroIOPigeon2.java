package first.robot.subsystems.drive.io;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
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

  public GyroIOPigeon2(int busId, int canId) {
    pigeon = new Pigeon2(canId, new CANBus(CANPort.values()[busId]));
    yaw = pigeon.getYaw(false);
    yawVelocity = pigeon.getAngularVelocityZWorld(false);
    // Phoenix sends this one 10 times a second on a CAN 2.0 bus unless it's asked for more.
    yawVelocity.setUpdateFrequency(50.0);
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    // Only an error counts as disconnected, same as in ModuleIOTalonFX. Drive ignores the yaw
    // while the Pigeon is out.
    inputs.connected = !BaseStatusSignal.refreshAll(false, yaw, yawVelocity).isError();
    inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
    inputs.yawVelocityRadPerSec = Math.toRadians(yawVelocity.getValueAsDouble());
  }
}

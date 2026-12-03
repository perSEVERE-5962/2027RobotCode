package first.robot.subsystems.drive.io;

import org.wpilib.math.geometry.Rotation2d;

/** A gyro that reports whatever the test sets. */
public class FakeGyroIO implements GyroIO {
  public boolean connected = true;
  public double yawRad;

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = connected;
    inputs.yawPosition = new Rotation2d(yawRad);
    inputs.odometryYawPositions = new Rotation2d[] {inputs.yawPosition};
  }
}

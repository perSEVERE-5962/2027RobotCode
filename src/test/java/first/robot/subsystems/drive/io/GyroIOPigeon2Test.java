package first.robot.subsystems.drive.io;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.sim.Pigeon2SimState;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/** Runs GyroIOPigeon2 on CTRE's simulated Pigeon, in real time. ModuleIOTalonFXSim says why. */
class GyroIOPigeon2Test {
  private static final double TIMEOUT_SECONDS = 2.0;

  // Every test gets its own Pigeon, same reason as the Talons in ModuleIOTalonFXTest.
  private static int nextCanId = 1;

  private final GyroIOInputsAutoLogged inputs = new GyroIOInputsAutoLogged();
  private GyroIOPigeon2 io;
  private Pigeon2SimState sim;

  @BeforeAll
  static void startHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void build() {
    io = new GyroIOPigeon2(2, nextCanId++);
    sim = io.pigeon.getSimState();
  }

  private void runUntil(BooleanSupplier condition) {
    long end = System.nanoTime() + (long) (TIMEOUT_SECONDS * 1e9);
    do {
      try {
        Thread.sleep(5);
      } catch (InterruptedException e) {
        throw new IllegalStateException(e);
      }
      io.updateInputs(inputs);
    } while (!condition.getAsBoolean() && System.nanoTime() < end);
  }

  @Test
  void yawComesOutInRadians() {
    sim.setRawYaw(90.0);

    runUntil(() -> inputs.connected && Math.abs(inputs.yawPosition.getDegrees() - 90.0) < 0.01);

    assertTrue(inputs.connected);
    assertEquals(Math.PI / 2, inputs.yawPosition.getRadians(), 1e-3);
  }

  @Test
  void turnRateComesOutInRadiansPerSecond() {
    sim.setAngularVelocityZ(45.0);

    runUntil(() -> Math.abs(inputs.yawVelocityRadPerSec - Math.PI / 4) < 1e-3);

    assertEquals(Math.PI / 4, inputs.yawVelocityRadPerSec, 1e-3);
  }
}

package first.robot.commands;

import first.robot.subsystems.drive.Drive;
import java.util.Locale;
import org.littletonrobotics.junction.LoggedRobot;
import org.wpilib.command3.Command;

/**
 * Finds the drive kS and kV. Run it on the floor with lots of room, not on blocks, after the wheel
 * offsets are set. Hold B in Utility and the robot creeps forward faster and faster. Let go before
 * it runs out of room and it prints kS in volts and kV in volts per wheel rad/s.
 */
public final class FeedforwardCharacterization {
  static final double RAMP_VOLTS_PER_SECOND = 0.1;
  // Loops at zero volts first, so the wheels are straight before anything moves.
  static final int STRAIGHTEN_LOOPS = 50;
  // Below this the wheel is still stuck on friction, and those samples aren't on the line.
  static final double MOVING_RAD_PER_SEC = 0.1;

  private FeedforwardCharacterization() {}

  /** A least-squares line, volts = kS + kV * velocity, kept as running sums. */
  static final class Fit {
    private int samples;
    private double sumVelocity;
    private double sumVolts;
    private double sumVelocitySquared;
    private double sumVelocityTimesVolts;
    private double minVelocity = Double.POSITIVE_INFINITY;
    private double maxVelocity = Double.NEGATIVE_INFINITY;

    void add(double velocity, double volts) {
      samples++;
      sumVelocity += velocity;
      sumVolts += volts;
      sumVelocitySquared += velocity * velocity;
      sumVelocityTimesVolts += velocity * volts;
      minVelocity = Math.min(minVelocity, velocity);
      maxVelocity = Math.max(maxVelocity, velocity);
    }

    int samples() {
      return samples;
    }

    // The same speed every sample means there's no line, and rounding can still leave kV finite
    // then (the 0.2 rad/s test).
    boolean speedChanged() {
      return maxVelocity > minVelocity;
    }

    double kV() {
      return (samples * sumVelocityTimesVolts - sumVelocity * sumVolts)
          / (samples * sumVelocitySquared - sumVelocity * sumVelocity);
    }

    double kS() {
      return (sumVolts - kV() * sumVelocity) / samples;
    }
  }

  public static Command create(Drive drive) {
    // One slot so whenCanceled can see the run that just ended. It starts with an empty fit since
    // a cancel can come before the first run.
    Fit[] latest = {new Fit()};
    return drive
        .run(
            coroutine -> {
              var fit = new Fit();
              latest[0] = fit;
              for (int i = 0; i < STRAIGHTEN_LOOPS; i++) {
                drive.runCharacterization(0.0);
                coroutine.yield();
              }
              double volts = 0.0;
              while (true) {
                volts += RAMP_VOLTS_PER_SECOND * LoggedRobot.defaultPeriodSecs;
                drive.runCharacterization(volts);
                coroutine.yield();
                // The velocity read after the yield is the one this voltage produced.
                double velocity = drive.getCharacterizationVelocity();
                // NaN, from a drive motor that's out, fails this too, so that sample is dropped.
                if (velocity > MOVING_RAD_PER_SEC) {
                  fit.add(velocity, volts);
                }
              }
            })
        .whenCanceled(() -> System.out.println(report(latest[0])))
        .whenExited(drive::stop)
        .named("Feedforward Characterization");
  }

  static String report(Fit fit) {
    if (fit.samples() < 2) {
      return "Drive feedforward: the wheels never moved, so there's nothing to fit.";
    }
    // Speeds a hair apart can still round the bottom of kV to zero.
    if (!fit.speedChanged() || !Double.isFinite(fit.kV())) {
      return "Drive feedforward: the wheel speed never changed, so there's nothing to fit.";
    }
    return String.format(
        Locale.ROOT,
        "Drive feedforward from %d samples: kS = %.4f volts, kV = %.4f volts per wheel rad/s",
        fit.samples(),
        fit.kS(),
        fit.kV());
  }
}

package first.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.FakeDriverStation;
import first.robot.RobotIdentity;
import first.robot.commands.FeedforwardCharacterization.Fit;
import first.robot.config.RobotConfig;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.io.FakeGyroIO;
import first.robot.subsystems.drive.io.FakeModuleIO;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.util.function.IntConsumer;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Rotation2d;

class FeedforwardCharacterizationTest {
  private static final double KS = 0.2;
  private static final double KV = 0.12;

  @Test
  void fitFindsTheLine() {
    var fit = new Fit();
    for (double velocity = 1.0; velocity <= 20.0; velocity += 1.0) {
      fit.add(velocity, KS + KV * velocity);
    }

    assertEquals(KS, fit.kS(), 1e-9);
    assertEquals(KV, fit.kV(), 1e-9);
    assertEquals(20, fit.samples());
  }

  @Test
  void reportSaysTheWheelsNeverMoved() {
    assertTrue(FeedforwardCharacterization.report(new Fit()).contains("never moved"));
  }

  // Two samples at the same speed don't make a line.
  @Test
  void reportSaysWhenTheSpeedNeverChanged() {
    var fit = new Fit();
    fit.add(1.0, 0.5);
    fit.add(1.0, 0.6);
    assertTrue(FeedforwardCharacterization.report(fit).contains("never changed"));
  }

  @Test
  void reportCatchesAConstantSpeedThatRoundsOff() {
    var fit = new Fit();
    for (double volts : new double[] {0.5, 0.6, 0.7, 0.8, 0.9}) {
      fit.add(0.2, volts);
    }

    assertTrue(
        Double.isFinite(fit.kV()), "rounding leaves kV finite here, so infinity alone misses it");
    assertTrue(FeedforwardCharacterization.report(fit).contains("never changed"));
  }

  @Test
  void reportCatchesSpeedsAHairApart() {
    var fit = new Fit();
    fit.add(1.0, 1.0);
    fit.add(1.0 + 1e-9, 2.0);

    assertTrue(FeedforwardCharacterization.report(fit).contains("never changed"));
  }

  /** Runs the ramp up to 2 volts on fake wheels, then lets go. Returns what it printed. */
  private static String runTheRamp(FakeModuleIO[] modules, IntConsumer everyLoop) {
    FakeDriverStation.enableTeleop();
    for (var module : modules) {
      module.staticVolts = KS;
      module.voltsPerRadPerSec = KV;
      module.angle = Rotation2d.fromDegrees(30);
    }
    var scheduler = Scheduler.createIndependentScheduler();
    var drive =
        new Drive(
            RobotConfig.forIdentity(RobotIdentity.SIM), true, new FakeGyroIO(), modules, scheduler);
    var command = FeedforwardCharacterization.create(drive);
    scheduler.schedule(command);

    // 20 seconds of ramp gets to 2 volts.
    for (int i = 0; i < FeedforwardCharacterization.STRAIGHTEN_LOOPS + 1000; i++) {
      everyLoop.accept(i);
      drive.periodic();
      scheduler.run();
    }
    assertEquals((2.0 - KS) / KV, modules[0].velocityRadPerSec, 0.05, "should be at 2 volts");
    var console = new ByteArrayOutputStream();
    var realConsole = System.out;
    System.setOut(new PrintStream(console));
    try {
      scheduler.cancel(command);
    } finally {
      System.setOut(realConsole);
    }
    return console.toString();
  }

  @Test
  void rampOnTheDriveRecoversItsFeedforward() {
    var modules = FakeModuleIO.four();
    String report = runTheRamp(modules, loop -> {});

    assertTrue(report.contains("kS = 0.2000 volts, kV = 0.1200 volts"), report);
    assertEquals(0.0, modules[0].angle.getDegrees(), 1e-9, "wheels should have been straightened");
    assertTrue(modules[0].driveNeutral, "letting go should stop the drive right away");
  }

  // A drive motor that's out reads 0. Averaged in, the wheels would look slower and kV would come
  // out too big.
  @Test
  void aDriveMotorThatDropsOutIsLeftOutOfTheFit() {
    var modules = FakeModuleIO.four();
    int rampStart = FeedforwardCharacterization.STRAIGHTEN_LOOPS;
    String report =
        runTheRamp(
            modules,
            loop -> modules[3].driveConnected = loop < rampStart + 300 || loop >= rampStart + 600);

    assertTrue(report.contains("kS = 0.2000 volts, kV = 0.1200 volts"), report);
  }
}

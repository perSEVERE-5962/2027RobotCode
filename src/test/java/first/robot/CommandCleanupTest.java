package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;

/**
 * Where a command's cleanup has to go. Canceling a v3 command just stops resuming its coroutine, so
 * a finally block around the body never runs. Use whenCanceled, or whenExited if the cleanup should
 * also happen on a normal finish.
 */
class CommandCleanupTest {
  private final Scheduler scheduler = Scheduler.createIndependentScheduler();
  private final DummyMechanism mechanism = new DummyMechanism("Arm", scheduler, true);
  private final List<String> cleanups = new ArrayList<>();

  @Test
  void cancelSkipsFinally() {
    Command command =
        mechanism
            .run(
                coroutine -> {
                  try {
                    coroutine.park();
                  } finally {
                    cleanups.add("finally");
                  }
                })
            .named("Parked");
    start(command);

    scheduler.cancel(command);
    scheduler.run();

    assertEquals(List.of(), cleanups);
  }

  @Test
  void cancelRunsWhenCanceled() {
    Command command =
        mechanism.run(Coroutine::park).whenCanceled(() -> cleanups.add("canceled")).named("Parked");
    start(command);

    scheduler.cancel(command);

    assertEquals(List.of("canceled"), cleanups);
  }

  @Test
  void whenCanceledDoesNotRunOnANormalFinish() {
    Command command =
        mechanism
            .run(Coroutine::yield)
            .whenCanceled(() -> cleanups.add("canceled"))
            .whenExited(() -> cleanups.add("exited"))
            .named("One Loop");
    start(command);

    scheduler.run();

    assertEquals(List.of("exited"), cleanups);
  }

  @Test
  void whenExitedAlsoRunsOnCancel() {
    Command command =
        mechanism.run(Coroutine::park).whenExited(() -> cleanups.add("exited")).named("Parked");
    start(command);

    scheduler.cancel(command);

    assertEquals(List.of("exited"), cleanups);
  }

  private void start(Command command) {
    scheduler.schedule(command);
    scheduler.run();
  }
}

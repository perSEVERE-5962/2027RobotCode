package first.robot;

import org.wpilib.command3.Scheduler;

/** Owns the robot's scheduler. */
public class RobotContainer {
  // Nothing in this repo runs Scheduler.getDefault(), so anything bound to it never fires.
  // Triggers, controllers and mechanisms all use the default unless they're handed this one, and
  // RobotModeTriggers always does.
  private final Scheduler scheduler = Scheduler.createIndependentScheduler();

  private int schedulerFaults;
  private String lastSchedulerFault = "";

  public void periodic() {
    // v3 removes a failed command and rethrows its RuntimeException. Catch it so robotPeriodic()
    // can finish. An Error isn't caught and still escapes.
    try {
      scheduler.run();
    } catch (RuntimeException e) {
      schedulerFaults++;
      lastSchedulerFault = e.getClass().getSimpleName() + ": " + e.getMessage();
      if (schedulerFaults == 1) {
        // Once per boot. A command that throws every loop would flood the console otherwise.
        e.printStackTrace();
      }
    }
  }

  Scheduler scheduler() {
    return scheduler;
  }

  public int schedulerFaults() {
    return schedulerFaults;
  }

  public String lastSchedulerFault() {
    return lastSchedulerFault;
  }
}

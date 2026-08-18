
package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.Timer;
import java.util.function.BooleanSupplier;

public class RunWithTimeout extends Command {
  private final Runnable action;          // The thing to do each loop
  private final Runnable endAction;       // What to do when finished (optional)
  private final BooleanSupplier condition;
  private final double timeoutSeconds;
  private final Timer timer = new Timer();

  public RunWithTimeout(Runnable action, Runnable endAction, BooleanSupplier condition, double timeoutSeconds) {
    this.action = action;
    this.endAction = endAction;
    this.condition = condition;
    this.timeoutSeconds = timeoutSeconds;
  }

  @Override
  public void initialize() {
    timer.reset();
    timer.start();
    action.run();  // Keep running the action
  }

  @Override
  public void execute() {
    
  }

  @Override
  public void end(boolean interrupted) {
    if (endAction != null) {
      endAction.run();
    }
  }

  @Override
  public boolean isFinished() {
    return condition.getAsBoolean() || timer.hasElapsed(timeoutSeconds);
  }
}
 


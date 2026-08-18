package frc.robot.commands;

import static frc.robot.Util.logf;
import edu.wpi.first.wpilibj2.command.Command;


public class MoveArmCommand extends Command {
  double degrees;
  int count = 0;
 

  public MoveArmCommand(double degrees) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.degrees = degrees;
    this.count = (int) degrees * 10;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    this.count = (int) degrees * 10;
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {}

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    logf("Move ARM ended ");
  }

  @Override
  public boolean isFinished() {
    count--;
    return count < 0;
  }
}

package frc.robot.commands;

import static frc.robot.Util.logf;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Robot;

public class TestCommands {

  // private static boolean driveCoralLeft = false; // which side the robot scores
  // coral on

  private static void setLeftOrRight(boolean value) {
    logf("Set Coral Value %b", value);
    Robot.driveCoralLeft = value;
  }

  public static Command setCoralLeft() {
    logf("Set Left");
    return Commands.runOnce(() -> setLeftOrRight(true));
  }

  public static Command setCoralRight() {
    logf("Set Right");
    return Commands.runOnce(() -> setLeftOrRight(false));
  }

  public static Command showCoralSide() {
     return new ConditionalCommand(Print("True"), Print("False"), () -> Robot.driveCoralLeft);
  }

  public static Command Print(String s) {
    return new InstantCommand(new Runnable() {
      public void run() {
        logf(s);
      }
    });
  }
  
}

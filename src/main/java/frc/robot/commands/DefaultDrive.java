package frc.robot.commands;

import static frc.robot.Util.logf;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Robot;
import frc.robot.subsystems.DiffDriveTrain;

public class DefaultDrive extends Command {

  DiffDriveTrain drive;
  CommandXboxController driveController;
  
  // Creates a new DefaultDrive.
  public DefaultDrive(DiffDriveTrain drive, CommandXboxController drivecontroller) {
    this.drive = drive;
    this.driveController = drivecontroller;
    addRequirements(drive);
  }

  @Override
  public void execute() {
    // This method will be called once per scheduler run
    // Make sure that you declare this subsystem in RobotContainer.java
    double leftStick = -driveController.getRawAxis(1);
    double rightStick = driveController.getRawAxis(5); // make forward stick positive
    if (Robot.count % 250 == -1) { // -1 will disable the log, set to 0 to enable log
      logf("Drive stick left:%.2f right:%.2f", leftStick, rightStick);
    }
    SmartDashboard.putNumber("Right Stick", rightStick);
    SmartDashboard.putNumber("Left Stick", leftStick);
    drive.tankDrive(rightStick, leftStick);
  }
}

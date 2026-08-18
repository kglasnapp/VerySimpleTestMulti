package frc.robot.subsystems;

import static frc.robot.Util.logf;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;

// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;

public class DriveTrainSubsystem extends SubsystemBase {
  public final static double MAX_VELOCITY_METERS_PER_SECOND = .1;
  TalonSRX talonDriveRight = new TalonSRX(2);
  TalonSRX talonDriveLeft = new TalonSRX(3);
  XboxController driveController;
  private double deadZone = 0.04;
  private double sensitivity = .8;

  public DriveTrainSubsystem(XboxController driveController, SlewRateLimiter sLX, SlewRateLimiter sLY) {
    logf("Start of Drive Train Subsystem");
    this.driveController = driveController;
    talonDriveRight.configFactoryDefault();
    talonDriveRight.setInverted(false); // pick CW versus CCW when motor controller is positive/green
    talonDriveLeft.configFactoryDefault();
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    // Make sure that you declare this subsystem in RobotContainer.java
    double leftStick = -driveController.getRawAxis(1);
    talonDriveLeft.set(ControlMode.PercentOutput, leftStick);
    double rightStick = driveController.getRawAxis(5); // make forward stick positive
    talonDriveRight.set(ControlMode.PercentOutput, rightStick);
    if (Robot.count % 250 == -1) { // -1 will disable the log, set to 0 to enable log
      logf("Drive stick left:%.2f right:%.2f", leftStick, rightStick);
    }
    SmartDashboard.putNumber("Right Stick", rightStick);
    SmartDashboard.putNumber("Left Stick", leftStick);
  }

  public void tankDrive(double right, double left) {
    talonDriveLeft.set(ControlMode.PercentOutput, left);
    talonDriveRight.set(ControlMode.PercentOutput, right);
  }

  public void arcadeDrive(double xValue, double yValue) {

    yValue = correctForDeadZone(yValue) * sensitivity;
    xValue = correctForDeadZone(xValue) * sensitivity;

    double leftPower = yValue - xValue;
    double rightPower = yValue + xValue;

    // leftMotor.set(clip(leftPower, -1.0, 1.0));
    // rightMotor.set(clip(rightPower, -1.0, 1.0));

    // leftFollowMotor.set(clip(leftPower, -1.0, 1.0));
    // rightFollowMotor.set(clip(rightPower, -1.0, 1.0));

    talonDriveLeft.set(ControlMode.PercentOutput, clip(leftPower, -1.0, 1.0));
    talonDriveRight.set(ControlMode.PercentOutput, clip(rightPower, -1.0, 1.0));

      if (Robot.count % 20 == 0) {
        logf("Arcade Drive Speed  r:%.3f l:%.3f", rightPower, leftPower);
      }
  }

  private double correctForDeadZone(double speed) {
    if (Math.abs(speed) < deadZone) {
      return 0;
    }
    return speed;
  }

  public static double range(double val, double fromMin, double fromMax, double toMin, double toMax) {
    return (val - fromMin) * (toMax - toMin) / (fromMax - fromMin) + toMin;
}

public static double clip(double number, double min, double max) {
    if (number < min)
        return min;
    if (number > max)
        return max;
    return number;
}

  public Command MoveToPositionCommand(double position) {
    return run(() -> MoveToPosition(position))
        .until(() -> Math.abs(5 - position) < 0.5);
  }

  public void MoveToPosition(double x) {
    logf("Hit Move");
  }
}
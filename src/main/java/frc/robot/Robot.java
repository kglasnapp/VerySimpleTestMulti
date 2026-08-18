// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static frc.robot.Util.logf;

import java.util.Optional;



import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.DigitalOutput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  public static int count = 0;
  public static RobotContainer robotContainer;
  public static Optional<Alliance> alliance;
  //public static Navx navx = new Navx()

  //public static AHRS yawProvider = new AHRS(NavXComType.kMXP_SPI);
  public static double yaw = 0;
  public static boolean driveCoralLeft = false; // which side the robot scores coral on
  // Initializes an AnalogInput on port 0
  AnalogInput sensor = new AnalogInput(0);
  DigitalOutput led = new DigitalOutput(8); // Added for testing led, remove when subsystem is created

  @Override
  public void robotInit() {
    robotContainer = new RobotContainer();
    alliance = DriverStation.getAlliance();
    logf("Start robot with alliance %s", alliance.toString());
  }

  @Override
  public void teleopInit() {
    count = 0;
    logf("Start Teleop");
  }

  @Override
  public void robotPeriodic() {
    //yaw = yawProvider.getYaw();
    yaw = 0;
    CommandScheduler.getInstance().run();
    count++;
    //SmartDashboard.putBoolean("Coral Left", driveCoralLeft);
    SmartDashboard.putNumber("Count", count);
  }

  @Override
  public void disabledPeriodic() {
  }

  @Override
  public void teleopPeriodic() {
    SmartDashboard.putNumber("Yaw", yaw);
    SmartDashboard.putNumber("Sensor", sensor.getValue());
    SmartDashboard.putNumber("Average", sensor.getAverageVoltage());
    led.set(count % 100 > 50); // Added for testing led, remove when subsystem is
    logGCollections();
  }

  private long lastMem = 0;
  private double lastTime = 0;

  private void logGCollections() {
    if (count % 20 == 0) {
      long mem = Runtime.getRuntime().freeMemory();
      if (mem > lastMem) {
        double ti = System.currentTimeMillis() / 1000.0;
        logf("A GC was done and freed:%d mem:%d time:%.2f", mem - lastMem, mem, ti - lastTime);
        lastTime = ti;

      }
      SmartDashboard.putNumber("Free Mem", mem);
      lastMem = mem;
    }
  }
}
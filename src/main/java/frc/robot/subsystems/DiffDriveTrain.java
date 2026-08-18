package frc.robot.subsystems;

import static frc.robot.Util.logf;

import com.ctre.phoenix.motorcontrol.can.WPI_TalonSRX;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
// import static frc.robot.Util.logf;

public class DiffDriveTrain extends SubsystemBase {

    public final static double MAX_VELOCITY_METERS_PER_SECOND = .1;
    WPI_TalonSRX talonDriveRight = new WPI_TalonSRX(2);
    WPI_TalonSRX talonDriveLeft = new WPI_TalonSRX(3);
    XboxController driveController;
    private DifferentialDrive m_Drive = new DifferentialDrive(talonDriveLeft, talonDriveRight);

    private double deadZone = 0.04;
    // private double sensitivity = .8;

    public DiffDriveTrain(XboxController driveController, SlewRateLimiter sLX, SlewRateLimiter sLY) {
        logf("Start of Diff Drive Train Subsystem");
        this.driveController = driveController;
        talonDriveRight.configFactoryDefault();
        talonDriveRight.setInverted(false); // pick CW versus CCW when motor controller is positive/green
        talonDriveLeft.configFactoryDefault();
    }

    @Override
    public void periodic() {
    }

    public void tankDrive(double rightStick, double leftStick) {
        m_Drive.tankDrive(leftStick, rightStick);
    }

    public void arcadeDrive(double xValue, double yValue) {
        //logf("Arcade x:%.2f y:%.2f", xValue, yValue);
        m_Drive.arcadeDrive(xValue, yValue);
    }

    public double correctForDeadZone(double speed) {
        if (Math.abs(speed) < deadZone) {
            return 0;
        }
        return speed;
    }

    public static double range(double val, double fromMin, double fromMax, double toMin, double toMax) {
        return (val - fromMin) * (toMax - toMin) / (fromMax - fromMin) + toMin;
    }

    public double clip(double number, double min, double max) {
        if (number < min)
            return min;
        if (number > max)
            return max;
        return number;
    }

}

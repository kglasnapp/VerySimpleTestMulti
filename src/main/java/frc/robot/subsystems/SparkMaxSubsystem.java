package frc.robot.subsystems;

import static frc.robot.Util.logf;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SparkMaxSubsystem extends SubsystemBase {
    // Set CAN ID and motor type (use Brushless or Brushed as needed)
    private final SparkMax motor = new SparkMax(11, MotorType.kBrushless);
    XboxController driveController;

    public SparkMaxSubsystem(XboxController driveController) {
        logf("Start of SparkMax Motors Subsystem");
        this.driveController = driveController;
    }

    @Override
    public void periodic() {
        double rightTrigger = driveController.getRightTriggerAxis();
        double leftTrigger = driveController.getLeftTriggerAxis();
        if (rightTrigger > .05) {
            motor.set(rightTrigger);
        } else if (leftTrigger > .05) {
            motor.set(-leftTrigger);
        } else {
            motor.set(0);
        }
    }
}

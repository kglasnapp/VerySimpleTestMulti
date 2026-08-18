package frc.robot.subsystems;


    
import static frc.robot.Util.logf;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SparkMaxSimple extends SubsystemBase {
    // Set CAN ID and motor type (use Brushless or Brushed as needed)
    private final SparkMax motor = new SparkMax(11, MotorType.kBrushless);

    public SparkMaxSimple() {
        logf("Start of SparkMax Motors Subsystem");
    }

    @Override
    public void periodic() {
        
    }

    public void setSpeed(double speed) {
        motor.set(speed);
        logf("Set Speed:%.2f", speed);
    }
}



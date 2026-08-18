
package frc.robot.subsystems;

import static frc.robot.Util.logf;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;

public class TestBrakeMode extends SubsystemBase {
    // Define the TalonFX motor controller for the Kraken X60
    private TalonFX krakenMotor;
    private final int CAN_ID = 31; // Replace with your motor's CAN ID
    private XboxController controller;
    private TalonFXConfiguration config;

    public TestBrakeMode(XboxController controller) {
        this.controller = controller;
        // Initialize the Kraken X60 motor with the specified CAN ID
        krakenMotor = new TalonFX(CAN_ID);

        // Create a configuration object for the TalonFX
        config = new TalonFXConfiguration();

        // Set the neutral mode to brake
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        // Apply the configuration to the motor
        StatusCode status = krakenMotor.getConfigurator().apply(config);

        // Set the inverted 
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        // Apply the configuration to the motor
        status = krakenMotor.getConfigurator().apply(config);

        // Check if the configuration was applied successfully
        if (status.isOK()) {
            logf("Kraken X60 brake mode set successfully.");
        } else {
            logf("Failed to set brake mode: " + status.toString());
        }

    }

    @Override
    public void periodic() {
        // Example: Set motor to neutral (brake mode will engage when output is 0)
        // krakenMotor.setControl(new NeutralOut());
        double speed = controller.getLeftTriggerAxis();
        krakenMotor.set(speed);
        if (Robot.count % 50 == 0 && Math.abs(speed) > .1) {
            logf("Brake Mode:%s speed:%.3f", config.MotorOutput.NeutralMode.toString(), speed);
        }

        // Optional: Example to set motor speed (brake mode applies when stopping)
        // DutyCycleOut request = new DutyCycleOut(0.5); // 50% output
        // krakenMotor.setControl(request);
    }
}
package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class CatchSubsystem extends SubsystemBase {

    public final TalonFX m_catchMotor;
    private final TalonFXConfiguration config;
    private final VelocityVoltage velocityRequest;

    public CatchSubsystem() {
        m_catchMotor = new TalonFX(20); // Remember to set the motor IDs
        config = new TalonFXConfiguration();
        velocityRequest = new VelocityVoltage(0);

        config.Slot0.kP = 0.01;
        config.Slot0.kI = 0.00;
        config.Slot0.kD = 0.00;
        config.Slot0.kS = 0.25;
        config.Slot0.kV = 0.12;
        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive; 

        // configs.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        m_catchMotor.getConfigurator().apply(config);
    }

    public void setVelocitySetpoint(double value) {
        m_catchMotor.setControl(velocityRequest.withVelocity(value/60).withEnableFOC(true));
    }

    public Command intakeSpin(double value) {
        return Commands.runOnce(()->setVelocitySetpoint(value));
    }

    public double getVelocity() {
        return m_catchMotor.getVelocity().getValueAsDouble() * 60;
    }

    public Command stopIntake() {
        return Commands.runOnce(()->m_catchMotor.stopMotor());
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("IntakeSpinVel", getVelocity());
    }
}

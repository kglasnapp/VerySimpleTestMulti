package frc.robot.subsystems;

//import static frc.robot.utilities.Util.logf;
import static frc.robot.Util.logf;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

//import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;

public class HotDog extends SubsystemBase {
    public final TalonFX m_velocityMotor;
    private final TalonFXConfiguration configs = new TalonFXConfiguration();
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0);
    private double tolerance = 50;
    private double targetRPM = 0;

    public HotDog() {
        m_velocityMotor = new TalonFX(60); // Remember to set the motor IDs
        configs.Slot0.kP = 0.01;
        configs.Slot0.kI = 0.00;
        configs.Slot0.kD = 0.00;
        configs.Slot0.kS = 0.25;
        configs.Slot0.kV = 0.1; // Was .12
        configs.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        m_velocityMotor.getConfigurator().apply(configs);
    }

    public Command setVelocitySetpoint(double value) {
        return Commands.runOnce(
                () -> m_velocityMotor.setControl(velocityRequest.withVelocity(value / 60).withEnableFOC(true)));
    }

    public Command stop() {
        return Commands.runOnce(() -> m_velocityMotor.stopMotor());
    }

    /** Current velocity of the motor, in RPM. */
    public double getVelocityRPM() {
        return m_velocityMotor.getVelocity().getValueAsDouble() * 60.0;
    }

    /**
     * Sets the closed-loop velocity target. RPM in, RPS out to the API (Phoenix 6
     * is in rotations/sec).
     */
    private void setVelocityRPM(double rpm) {
        targetRPM = rpm;
        m_velocityMotor.setControl(velocityRequest.withVelocity(rpm / 60.0));
    }

    /** True if the current velocity is within tolerance of the given target RPM. */
    public boolean atSpeed(double targetRPM) {
        return Math.abs(getVelocityRPM() - targetRPM) <= tolerance;
    }

    /**
     * Command that drives the motor to {@code rpm} and holds it there,
     * stopping the motor if interrupted. Finishes (without stopping the
     * motor) once the velocity is within tolerance, so it can be sequenced
     * with other commands, e.g. {@code runToSpeed(3000).andThen(...)}.
     */
    public Command runToSpeed(double rpm) {
        return Commands.run(() -> setVelocityRPM(rpm), this)
                .until(() -> atSpeed(rpm))
                .withName("RunToSpeed(" + rpm + " RPM)");
    }

    /**
     * Command that drives the motor to {@code rpm} for as long as it is
     * scheduled (e.g. bound to a button hold), and stops the motor the
     * moment it ends or is interrupted.
     */
    public Command holdAtSpeed(double rpm) {
        return Commands.runEnd(
                () -> setVelocityRPM(rpm),
                this::stop,
                this).withName("HoldAtSpeed(" + rpm + " RPM)");
    }

    public Command stopCommand() {
        return Commands.runOnce(this::stop, this);
    }

    @Override
    public void periodic() {
        if (Robot.count % 10 == 0) {
            SmartDashboard.putNumber("HotDog Velocity", getVelocityRPM());
            SmartDashboard.putBoolean("HotDog At Speed", atSpeed(targetRPM));
        }
        if (Robot.count % 100 == 0 && Math.abs(getVelocityRPM()) != 0) {
            logf("HotDog Velocity: %.2f, At Speed: %b Target:%.2f getVelocity:%.2f",
                    getVelocityRPM(), atSpeed(targetRPM), targetRPM, m_velocityMotor.get());
        }
    }
}

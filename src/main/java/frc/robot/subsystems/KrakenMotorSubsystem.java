package frc.robot.subsystems;

//import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.*;
import yams.motorcontrollers.remote.TalonFXWrapper;

public class KrakenMotorSubsystem extends SubsystemBase {

    private final TalonFX krakenMotor = new TalonFX(17);
    private final SmartMotorController motor;
    private final AngularVelocity MAX_ANGULAR_VELOCITY = RPM.of(6000);
    private final AngularAcceleration MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(6000);

    public KrakenMotorSubsystem() {
        SmartMotorControllerConfig config = new SmartMotorControllerConfig(this)
                // === CLOSED LOOP TUNING ===
                .withClosedLoopController(
                        0.5, // kP (tune this)
                        0.0, // kI
                        0.05 // kD
                )
                .withTrapezoidalProfile(MAX_ANGULAR_VELOCITY,
                        MAX_ANGULAR_ACCELERATION)

                // === GEARING (example: 10:1 reduction) ===
                .withGearing(new MechanismGearing(GearBox.fromReductionStages(10)))
                // === MOTOR SETTINGS ===
                .withIdleMode(MotorMode.BRAKE)
                .withMotorInverted(false)
                .withStatorCurrentLimit(Units.Amps.of(60))
                .withSupplyCurrentLimit(Units.Amps.of(40))
                // === FEEDFORWARD (tune these) ===
                .withFeedforward(new SimpleMotorFeedforward(0.0, 0.12, 0.015))
                .withControlMode(ControlMode.CLOSED_LOOP)
                // === TELEMETRY ===
                .withTelemetry("KrakenMotor", TelemetryVerbosity.HIGH);

        motor = new TalonFXWrapper(krakenMotor, DCMotor.getKrakenX60(1), config);
    }

    // ==================== CONTROL METHODS ====================

    /** Set velocity in Rotations per Second */
    public void setVelocity(LinearVelocity velocity) {
        motor.setVelocity(velocity);
    }

    /** Set position in Rotations (relative to current position or zero) */
    public void setPosition(Distance position) {
      
    }

    /** Open-loop duty cycle control (-1 to 1) */
    public Command setDutyCycle(double dutyCycle) {
        return Commands.runOnce(() -> motor.setDutyCycle(dutyCycle), this);
    }

    public void setDutyCycleContinuous(double dutyCycle) {
        motor.setDutyCycle(dutyCycle);
    }

    /** Stop the motor */
    public void stop() {
        motor.setDutyCycle(0);
    }

    /** SysId routine for characterization */
    // public Command sysId() {
    // return motor.sysId(Units.Volts.of(4), Units.Volts.of(1),
    // Units.Seconds.of(10));
    // }

    @Override
    public void periodic() {
        motor.updateTelemetry(); // Important for AdvantageScope / logging
    }

    @Override
    public void simulationPeriodic() {
        motor.simIterate();
    }
}
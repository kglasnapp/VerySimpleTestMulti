package frc.robot.subsystems;

import static frc.robot.Util.logf;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;

public class HoodSubsystem extends SubsystemBase {
    public final TalonFX m_hoodMotor;
    private final CANcoder absoluteEncoder;
    private final TalonFXConfiguration config;
    private final MotionMagicVoltage motionMagicVoltage;
    private final CANcoderConfiguration configEncoder;
    private double targetPosition;
    private double tolerance = 5 / 360; // rotations

    // Range of motion, in degrees
    public static final double MIN_ANGLE = 0.0;
    public static final double MAX_ANGLE = 50.0;

      public static final double MIN_ROTATION = MIN_ANGLE / 360.0;
    public static final double MAX_ROTATION = MAX_ANGLE / 360.0;

    // Motor rotations per 1 CANcoder rotation (CANcoder is mounted on the hood
    // output shaft)
    double rotorToSensorRatio = 4.5454;

    public HoodSubsystem() {
        m_hoodMotor = new TalonFX(60); // Remember to set the motor IDs
        absoluteEncoder = new CANcoder(61);
        config = new TalonFXConfiguration();
        configEncoder = new CANcoderConfiguration();
        motionMagicVoltage = new MotionMagicVoltage(0);

        configEncoder.MagnetSensor.MagnetOffset = 0.563476;

        config.Slot0.kP = 4.5;
        config.Slot0.kI = 0.00;
        config.Slot0.kD = 0.00;
        config.Slot0.kS = 0.25;
        config.Slot0.kV = 0.12;

        config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
        config.Feedback.FeedbackRemoteSensorID = absoluteEncoder.getDeviceID();
        config.Feedback.RotorToSensorRatio = rotorToSensorRatio; // motor -> CANcoder reduction
        config.Feedback.SensorToMechanismRatio = 1; // CANcoder is already on the mechanism

        config.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        // Motion Magic profile constraints — tune these for your mechanism.
        // Units are rotations/sec, rotations/sec^2, rotations/sec^3 (mechanism
        // rotations, since
        // SensorToMechanismRatio = 1 here, i.e. CANcoder rotations).
        config.MotionMagic.MotionMagicCruiseVelocity = 2.0; // max velocity
        config.MotionMagic.MotionMagicAcceleration = 4.0; // time to reach cruise velocity
        config.MotionMagic.MotionMagicJerk = 40.0; // time to reach max accel (0 = disabled)

        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_ROTATION;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_ROTATION;

        m_hoodMotor.getConfigurator().apply(config);
        absoluteEncoder.getConfigurator().apply(configEncoder);
        zeroEncoder();
    }

    public double getHoodPosition() {
        return absoluteEncoder.getAbsolutePosition().getValueAsDouble() * 360;
    }

    public Command setHoodPosition(double value) {
        return Commands.run(() -> setPositionWithEncoder(MathUtil.clamp(value / 360, MIN_ROTATION, MAX_ROTATION)), this)
                .until(() -> atPosition(MathUtil.clamp(value / 360, MIN_ROTATION, MAX_ROTATION)));
    }

    public void setPositionWithEncoder(double value) {
        targetPosition = MathUtil.clamp(value, MIN_ROTATION, MAX_ROTATION);
        m_hoodMotor.setControl(motionMagicVoltage.withPosition(targetPosition).withEnableFOC(true));
    }

    public void zeroEncoder() {
        absoluteEncoder.setPosition(0);
        m_hoodMotor.setPosition(0);
    }

    public Command stop() {
        return Commands.runOnce(() -> m_hoodMotor.stopMotor());
    }

    public boolean atPosition(double target) {
        return Math.abs(getHoodPosition() - target) <= tolerance;
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Hood Position", getHoodPosition() * 360);
        SmartDashboard.putNumber("Hood Target", targetPosition * 360);
        if (Robot.count % 50 * 2 == 0) {
            logf("Hood Position: %.2f, Target: %.2f, At Position: %b", getHoodPosition() * 360, targetPosition * 360,
                    atPosition(targetPosition));
        }
    }
}
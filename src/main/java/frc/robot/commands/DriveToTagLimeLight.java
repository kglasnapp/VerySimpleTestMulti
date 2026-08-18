package frc.robot.commands;

import static frc.robot.Util.logf;



import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.LimelightHelpers;
import frc.robot.Robot;
import frc.robot.subsystems.LimelightHelpers.PoseEstimate;
import frc.robot.subsystems.DiffDriveTrain;

public class DriveToTagLimeLight extends Command {
    private final DiffDriveTrain driveSubsystem;
    // private final NetworkTable m_limelightTable;
    // private final NetworkTableEntry targPose;
    private double tx,  ty, tz, tid, distToTarget;
    private boolean hasTarget;
    private Pose2d robotPose;
    private Pose2d fieldPose;

    // PID for turning (strafe/rotate) and distance
    private final PIDController m_turnPID = new PIDController(0.09, 0.0, 0.009); // Tune: P=0.02 for Limelight
    private final PIDController m_distancePID = new PIDController(5, 0.0, 0.0); // Was .1 Tune based on robot

    // private static final double TARGET_TAG_ID = 3; // Change to your tag
    private static final double ALIGN_THRESHOLD = .75; // Degrees for tx
    private static final double DISTANCE_THRESHOLD = 0.05; // Meters for tZ
    private static final double MAX_SPEED = 0.5; // [-1 to 1]
    private static final double DESIRED_DISTANCE = .75; // Meters to stop at
    private final Field2d m_field = new Field2d();
    private double startTime = 0;
    private double lastX = 0;
    private int transitions = 0;

    public DriveToTagLimeLight(DiffDriveTrain drivetrain) {
        driveSubsystem = drivetrain;
        // m_limelightTable = NetworkTableInstance.getDefault().getTable("limelight");

        // targPose = m_limelightTable.getEntry("targetpose_robotspace");

        // Reset PIDs
        m_turnPID.setTolerance(ALIGN_THRESHOLD);
        m_distancePID.setTolerance(DISTANCE_THRESHOLD);
        m_distancePID.setSetpoint(DESIRED_DISTANCE);

        addRequirements(drivetrain);
        logf("Start Drive to Tag Limelight");
    }

    @Override
    public void initialize() {
        // Set pipeline if needed: m_limelightTable.getEntry("pipeline").setNumber(0);
        // addRequirements(driveSubsystem);
        SmartDashboard.putData("Field", m_field);
        m_turnPID.reset();
        m_distancePID.reset();
        startTime = RobotController.getFPGATime();
        transitions = 0;
    }

    @Override
    public void execute() {
        // distToTarget = targPose.getDoubleArray(new double[6])[2];
        LimelightHelpers.SetRobotOrientation("limelight", Robot.yaw, 0, 0, 0, 0, 0);
        PoseEstimate pe = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight");
        distToTarget = pe.avgTagDist;
        robotPose = LimelightHelpers.getBotPose2d("limelight"); // needed
        fieldPose = LimelightHelpers.getBotPose2d_wpiBlue("limelight");
        tx = LimelightHelpers.getTX("limelight");
        ty = LimelightHelpers.getTY("limelight");
        tid = LimelightHelpers.getFiducialID("limelight");
        hasTarget = LimelightHelpers.getTV("limelight");

        m_field.setRobotPose(robotPose);
        m_field.setRobotPose(fieldPose);

        //Logger.recordOutput("MyPose", fieldPose);

        SmartDashboard.putNumber("tx", tx);
         SmartDashboard.putNumber("ty", ty);
        SmartDashboard.putNumber("tz", tz);
        SmartDashboard.putNumber("Dist", distToTarget);

        if (!hasTarget) {
            // No target: Stop could do a slow spin find tag
            driveSubsystem.tankDrive(0, 0);
            logf("No valid AprilTag detected %b tag:%.2f", hasTarget, tid);
            return;
        }

        // Turn to align get tx to 0
        double turnOutput = m_turnPID.calculate(tx, 0);

        if (Math.abs(tx) < 5.0) {
            turnOutput *= 4.5;
        }
        if (Math.abs(tx) < ALIGN_THRESHOLD) {
            turnOutput = 0;
        }
        if ((lastX < 0 && tx > 0) || lastX > 0 && tx < 0) {
            transitions++;
        }
        lastX = tx;
        // turnOutput = -Math.max(-MAX_SPEED, Math.min(MAX_SPEED, turnOutput));
        turnOutput = -driveSubsystem.clip(turnOutput, -.6, .6);

        // Drive forward based on distance
        double distanceError = DESIRED_DISTANCE - distToTarget;
        double driveOutput = m_distancePID.calculate(distanceError, 0); // Note: setpoint is 0 error
        driveOutput = -driveSubsystem.clip(driveOutput, -MAX_SPEED, MAX_SPEED);
        if (Robot.count % 5 == 0) {
            logf("Limelight %b dist:%.2f drive:%.2f tx:%.2f turn:%.2f",
                    hasTarget, distToTarget, driveOutput, tx, turnOutput);
        }
        // Simple arcade drive: forward + turn
        driveSubsystem.arcadeDrive(turnOutput, driveOutput);
        @SuppressWarnings("unused")
        StructPublisher<Pose2d> publisher = NetworkTableInstance.getDefault()
                .getStructTopic("MyPose", Pose2d.struct).publish();

    }

    @Override
    public boolean isFinished() {
        boolean res = hasTarget && Math.abs(tx) < ALIGN_THRESHOLD
                && Math.abs(distToTarget - DESIRED_DISTANCE) < DISTANCE_THRESHOLD;
        return res;
    }

    @Override
    public void end(boolean interrupted) {
        double elaspedTime = (RobotController.getFPGATime() - startTime) / 1000000;
        logf("Complete Drive to tag %s Align %s %.2f Distance %s %.2f in seconds:%.2f tansitions:%d",
                interrupted ? "---Failed---" : "Ok", Math.abs(tx) < ALIGN_THRESHOLD ? "Ok" : "Failed", tx,
                (Math.abs(distToTarget) - DESIRED_DISTANCE) < DISTANCE_THRESHOLD ? "Ok" : "Failed", distToTarget,
                elaspedTime, transitions);
        driveSubsystem.tankDrive(0, 0);
    }
}
package frc.robot;

//import static edu.wpi.first.units.Units.Inches;
//import static edu.wpi.first.units.Units.InchesPerSecond;
import static frc.robot.Util.logf;

import edu.wpi.first.math.filter.SlewRateLimiter;
//import edu.wpi.first.units.measure.Distance;
//import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DefaultDrive;
import frc.robot.commands.DriveToTagLimeLight;
import frc.robot.commands.RunWithTimeout;
import frc.robot.commands.StartCommand;
import frc.robot.subsystems.CatchSubsystem;
import frc.robot.subsystems.DiffDriveTrain;
import frc.robot.subsystems.DriveTrainSubsystem;
import frc.robot.subsystems.HoodSubsystem;
//import frc.robot.subsystems.KrakenSubsystem;
import frc.robot.subsystems.SparkMaxSimple;
import frc.robot.subsystems.TestMove;
import frc.robot.subsystems.VisionClaude;
import frc.robot.subsystems.HotDog;
import frc.robot.subsystems.IntakeTilt;

/**
 * This class is where the bulk of the robot should be declared. Since
 * be declared. Since Command-based is a
 * "declarative" paradigm, very little robot
 * logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).
 * Instead, the structure ofthe robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer extends SubsystemBase {
    final DigitalInput robotIDCheck = new DigitalInput(0);
    public VisionClaude vision = new VisionClaude("limelight", "ll");
    public final static CommandXboxController driveController = new CommandXboxController(0);
    public final static CommandXboxController operatorController = new CommandXboxController(1);
    // public final static XboxController operatorHID = operatorController.getHID();
    public final static XboxController driveHID = driveController.getHID();
    private static SlewRateLimiter sLX = new SlewRateLimiter(DriveTrainSubsystem.MAX_VELOCITY_METERS_PER_SECOND);
    private static SlewRateLimiter sLY = new SlewRateLimiter(DriveTrainSubsystem.MAX_VELOCITY_METERS_PER_SECOND);
    public final static DiffDriveTrain driveTrain = new DiffDriveTrain(driveHID, sLX, sLY);
    public final static HotDog hotDog = null; // = new HotDog();
    public final static CatchSubsystem catchSpin = null; // = new catchSpin();
    public final static HoodSubsystem hood = null; // new HoodSubsystem();
    public final static IntakeTilt intakeTilt = new IntakeTilt();
    // public final static DriveTrainSubsystem driveTrain = new
    // DriveTrainSubsystem(driveHID, sLX, sLY);
    // public final static TestMotorsSubsystem motorTest = new
    // TestMotorsSubsystem(driveHID);
    // public final static SparkMaxSubsystem sparkMotor = new
    // SparkMaxSubsystem(driveHID);
    // public final static TestBrakeMode tBrake = new TestBrakeMode(driveHID);
    // public final static KrakenSubsystem krakenMotor = new
    // KrakenSubsystem(driveHID);

    // IDs for the motors in this test suite
    public final int rightDrive = 2;
    public final int leftDrive = 3;
    public final int rightRedTest = 14;
    public final int lefttRedTest = 15;
    public final int cancoderTest = 23;
    public final int sparkMaxTest = 11;
    public final int krakenTest = 16;

    private boolean testPhotonVision = true;

    private final Servo servo = new Servo(8);;
    private double servoAngle = 135;

    private enum LATCH {
        LOCKED, CENTERED, UNLOCKED, INCREMENT
    };

    private SparkMaxSimple motor = new SparkMaxSimple();
    private TestMove testMove = new TestMove();
    // private KrakenMotorSubsystem krakenMotor = new KrakenMotorSubsystem();
    // private KrakenSubsystem kraken = new KrakenSubsystem(driveHID);

    // The container for the robot. Contains subsystems, OI devices, and commands.

    public RobotContainer() {
        // Set the default Robot Mode to Cube

        setLatch(LATCH.LOCKED);
        logf("Creating RobotContainer");
        initNeoPixel();
        driveTrain.setDefaultCommand(
                new DefaultDrive(
                        driveTrain,
                        driveController));

        if (testPhotonVision) {
            // new PhotonVisionPose();
        } else {
            // new LimeLightPose();
        }
        configureButtonBindingsMulti();
        getUSBDevices();
    }

    public void getUSBDevices() {
        logf("Getting USB devices");
        for (int port = 0; port < 6; port++) {
            String name = DriverStation.getJoystickName(port);
            if (!name.isEmpty()) {
                logf("Port:%d Name:%s ", port, name);
            }
        }
    }

    public double squareWithSign(double v) {
        return (v < 0) ? -(v * v) : (v * v);
    }

    @SuppressWarnings("unused")
    private void configureButtonBindings() {
        driveController.start().onTrue(new StartCommand());

        driveController.b().onTrue(new Command() {
            @Override
            public void initialize() {
                setLed(0, 128, 0, 0);
                setLatch(LATCH.LOCKED);
            }

            @Override
            public boolean isFinished() {
                return true;
            };
        });

        driveController.b().onTrue(new Command() {
            @Override
            public void initialize() {
                setLed(0, 0, 128, 0);
                setLatch(LATCH.UNLOCKED);
            }

            @Override
            public boolean isFinished() {
                return true;
            };
        });

        // Distance d = Distance.ofBaseUnits(10, Inches);
        // LinearVelocity l = LinearVelocity.ofBaseUnits(20, InchesPerSecond);

        // driveController.povUp().onTrue(new InstantCommand(() ->
        // kraken.setDutyCycle(.5)));
        // driveController.povRight().onTrue(new InstantCommand(() ->
        // kraken.setPosition(2.0)));
        // driveController.povDown().onTrue(new InstantCommand(() -> kraken.stop()));
        // driveController.povLeft().onTrue(new InstantCommand(() ->
        // kraken.setVelocity(50)));

        driveController.x().whileTrue(new DriveToTagLimeLight(driveTrain));

        operatorController.button(1).onTrue(Increment());
        operatorController.button(2).onTrue(new InstantCommand(() -> logf("myCount:%d", myCount)));
        operatorController.button(3).onTrue(runOnce(() -> putString("Counter Check:" + myCount)));
        operatorController.button(4).onTrue(runMotorTest(krakenTest));
        operatorController.button(5).onTrue(new InstantCommand(() -> motor.setSpeed(0.5)));
        operatorController.button(6).onTrue(new InstantCommand(() -> motor.setSpeed(0.0)));
        operatorController.button(8).onTrue(runMotorUsingSequence());
        operatorController.button(9).onTrue(new InstantCommand(() -> getUSBDevices()));
        operatorController.button(10).onTrue(new InstantCommand(() -> vision.logVisionResult()));
        // operatorController.button(9).onTrue(IncrementChain());
        // operatorController.button(10).onTrue(new InstantCommand(() -> logf("Button 10
        // pressed")));
        // operatorController.button(11).whileTrue(new RunCommand(() -> logf("Count:" +
        // Robot.count)));
        // operatorController.button(12).onTrue(new RunCommand(() -> logf("Count:%d",
        // Robot.count))
        // .until(() -> Robot.count > 1000).withTimeout(5.0));
        // operatorController.axisGreaterThan(1, .8).onTrue(new InstantCommand(new
        // Runnable() {
        // public void run() {
        // logf("Hit Axis 1");
        // }
        // }));
        // operatorController
        // .axisGreaterThan(1, -.8)
        // .onFalse(myLogf("On False"));

        // operatorController
        // .axisGreaterThan(1, -.8)
        // .onTrue(myLogf("On True"));

        // operatorController.axisGreaterThan(0, .8).onTrue(
        // runMotorCondition());

        // operatorController.axisLessThan(0, -.8).onTrue(new InstantCommand(() ->
        // pStart()) {
        // });
        // operatorController.axisLessThan(0, -.8)
        // .onTrue(new StartEndCommand(() -> putString("Sue Start Count:" +
        // Robot.count),
        // () -> putString("Sue End Count:" + Robot.count), this).withTimeout(2));
        // // operatorController.axisLessThan(0, -.8).onTrue(score);
    }

    void putString(String s) {
        logf(s);
    }

    Command pStart() {
        return new RunCommand(() -> logf("Start"));
    }

    Command pEnd() {
        return new RunCommand(() -> logf("End"));
    }

    public Command score() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> logf("1")),
                new WaitCommand(1.0), // Wait for 3 seconds
                new InstantCommand(() -> logf("2")),
                new WaitCommand(1.0), // Wait for 3 seconds
                new InstantCommand(() -> logf("3")));
    }

    // FunctionalCommand(Runnable onInit, Runnable onExecute, Consumer<Boolean>
    // onEnd,BooleanSupplier isFinished, Subsystem... requirements)
    int count = 0;

    public Command MoveTo(int degrees) {
        return new FunctionalCommand(
                () -> {
                    logf("Init deg:%d", degrees);
                    count = degrees;
                },
                () -> count--,
                (Boolean b) -> {
                },
                () -> {
                    return count < 0;
                },
                this);
    }

    public class MoveCommand extends Command {
        int myCount = 0;
        int count = 0;

        /** Creates a new ReplaceMeCommand. */
        public MoveCommand(int count) {
            logf("Start Move count:%d", count);
            this.count = count;
        }

        @Override
        public void initialize() {
            myCount = count;
            logf("Init Move %d", myCount);
        }

        @Override
        public boolean isFinished() {
            myCount--;
            return myCount < 0;
        };
    }

    int target = 0;

    Command TestCmd1 = Commands.runOnce(() -> logf("***** Start Testcmd"))
            .andThen(new MoveCommand(50)) // Old style command
            .andThen(() -> logf("***** After old style command"))
            .andThen(() -> testMove.MoveToPositionCommand(200.0))
            .andThen(() -> logf("**** After until based command"))
            .andThen(() -> testMove.MoveToPositionCommand1(200.0))
            .andThen(() -> logf("**** After until based command1"))
            .andThen(() -> testMove.MoveToPositionCommand2(200.0))
            .andThen(() -> logf("**** After until based command1"))
            .andThen(new MoveCommand(100))
            .andThen(() -> logf("***** After old style command"))
            .andThen(MoveTo(200))
            .andThen(() -> logf("***** After functional based command"))
            .andThen(() -> logf("***** TestCmd ending"));

    public Command TestCmd2() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> logf("***** Start Sequence")),
                testMove.MoveToPositionCommand(50.0).until(testMove::isIdle),
                new InstantCommand(() -> logf("***** Mid Sequence")),
                testMove.MoveToPositionCommand(50.0),
                new InstantCommand(() -> logf("***** End Sequence")));
    }

    // Works
    public Command TestCmd3() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> logf("***** Start Sequence")),
                MoveTo(100),
                new InstantCommand(() -> logf("***** Mid Sequence")),
                MoveTo(200),
                new InstantCommand(() -> logf("***** End Sequence")));
    }

    Command TestCmd4 = new InstantCommand(() -> logf("***** Start Sequence"))
            .andThen(new MoveCommand(50))
            .andThen(() -> logf("***** Mid Point"))
            .andThen(new MoveCommand(100))
            .andThen(() -> logf("***** 2nd Mid Point"))
            .andThen(() -> moveTo(200))
            .andThen(() -> logf("***** Finished"));

    Command TestCmd5 = new InstantCommand(() -> logf("Start Up"))
            .andThen(new MoveCommand(100))
            .andThen(() -> logf("Mid Point"))
            .andThen(new MoveCommand(50))
            .andThen(() -> logf("finished"));

    private Command moveTo(int count) {
        Command runMotor = new RunCommand(() -> target = count);
        return runMotor.andThen(() -> target--)
                .until(() -> target < 0);
    }

    private Command runMotorTest(double speed) {
        Command runMotor = new RunCommand(() -> motor.setSpeed(speed));
        return runMotor.withTimeout(4).andThen(() -> motor.setSpeed(0));
    }

    // private Command runMotor1() {
    // return startEnd(this::q, this::r);
    // }

    // private Command runMotor2() {
    // return startEnd(this::q, this::r).withTimeout(2);
    // }

    public Command runMotorUsingChain() {
        return new InstantCommand(() -> motor.setSpeed(0.5)) // Start motor at 50% speed
                .andThen(new WaitCommand(3)) // Run for 3 seconds
                .andThen(new InstantCommand(() -> motor.setSpeed(0.0))); // Stop motor
    }

    Command runMotorUsingSequence() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> motor.setSpeed(0.5)), // Start motor at 50% speed
                new WaitCommand(3.0), // Wait for 3 seconds
                new InstantCommand(() -> motor.setSpeed(0.0)) // Stop motor
        );
    }

    private int myCount;

    private void upCount() {
        myCount += 1;
        logf("myCount:%d", myCount);
    }

    public Command Increment() {
        return new InstantCommand(() -> upCount());
    }

    public Command IncrementChain() {
        return new InstantCommand(() -> myCount += 1).andThen(new InstantCommand(() -> logf("count:%d", myCount)));
    }

    public Command runMotorCondition() {
        // Very similar to a Functional command
        return new RunWithTimeout(
                () -> motor.setSpeed(0.5), // Action: run motor forward
                () -> motor.setSpeed(0.0), // End action: stop motor
                () -> driveController.x().getAsBoolean(), // Condition: x switch pressed
                5.0 // Timeout: 5 seconds
        );
    }

    public Command IncrementWithWaitChain() {
        return new InstantCommand(() -> myCount += 1)
                .andThen(new InstantCommand(() -> logf("1st count:%d", myCount)))
                .andThen(new InstantCommand(() -> myCount += 1))
                .andThen(new WaitCommand(1))
                .andThen(new InstantCommand(() -> logf("2nd count:%d", myCount)))
                .andThen(new WaitCommand(1))
                .andThen(new InstantCommand(() -> logf("3rd count:%d", myCount)))
                .andThen(new WaitCommand(1))
                .andThen(new InstantCommand(() -> logf("4th count:%d", myCount)));
    }

    public Command showCount() {
        return this.runOnce(() -> logf("myCount:%d", myCount));
    }

    public Command myLogf(String pattern, Object... args) {
        return this.runOnce(() -> logf(pattern, args));
    }

    public Command myPrint(String s) {
        return new InstantCommand(() -> logf(s));
    }

    public Command MoveToPositionCommand(int position) {
        return run(() -> MoveToPosition(position))
                .until(() -> 0 < 0.5);
    }

    public void MoveToPosition(int x) {
        logf("Move To Position:%d Count:%d", x, Robot.count);
    }

    private void setLatch(LATCH latch) {
        switch (latch) {
            case LOCKED:
                servoAngle = 120;
                break;
            case UNLOCKED:
                servoAngle = 150;
                break;
            case CENTERED:
                servoAngle = 135;
                break;
            case INCREMENT:
                servoAngle += 15;
                if (servoAngle > 180)
                    servoAngle = 0;
        }
        logf("Latch %s angle:%.0f", latch, servoAngle);
        try {
            servo.setAngle(servoAngle);
        } catch (Exception e) {
            logf("Unable to set servo angle", e.toString());
        }
    }

    AddressableLED led;

    private AddressableLEDBuffer ledBuffer;
    private int numberOfLeds = 8;
    private int ledPort = 9;

    private void initNeoPixel() {
        logf("Init Led subsystem number:%d port:%d", numberOfLeds, ledPort);
        led = new AddressableLED(ledPort);
        ledBuffer = new AddressableLEDBuffer(numberOfLeds);
        led.setLength(ledBuffer.getLength());
        led.setData(ledBuffer);
        led.start();
        setAllColors(0, 0, 0);
    }

    private void setLed(int num, int r, int g, int b) {
        if (num < numberOfLeds && num >= 0) {
            try {
                ledBuffer.setRGB(num, r, g, b);
            } catch (Exception e) {
                logf("***** led number %d out of range", num);
            }
        } else {
            logf("!!!!!! led number %d out of range", num);
        }
        led.setData(ledBuffer);
    }

    private void setAllColors(int r, int g, int b) {
        for (int i = 0; i < numberOfLeds; i++) {
            setLed(i, r, g, b);
        }

    }

    // public Command shootCommand(HotDog hotDog, PositionSubsystem position,
    // CatchupSubsystem catchup, DrumstickSubsystem drumstick, HoodSubsystem hood){
    // return Commands.runOnce(()->logf("*****Starting shooter command")).andThen(
    // drumstick.shootCommand(position.getShooterRPM())).andThen(
    // Commands.runOnce(()->logf("*****Continuing shooter command"))).andThen(
    // hood.setHoodPosition(position.getHoodPosition())).andThen(
    // Commands.waitUntil(()->position.readyToShoot(drumstick, hood))).andThen(
    // catchup.setCatchupSetpoint(40).alongWith(hotDog.setVelocitySetpoint(40))).andThen(
    // Commands.runOnce(()->logf("*****Stopping shooter command")));
    // }

    // driveController.povUp().whileTrue(hotDog.setVelocitySetpoint(1000)).whileFalse(hotDog.stop());
    // driveController.povDown().whileTrue(intakeSpin.intakeSpin(1000)).whileFalse(intakeSpin.stopIntake());
    private void configureButtonBindingsMulti() {
        if (hotDog != null && catchSpin != null) {
            driveController.povUp().whileTrue(hotDog.setVelocitySetpoint(1000)).whileFalse(hotDog.stop());
            driveController.povDown().whileTrue(catchSpin.intakeSpin(1000)).whileFalse(catchSpin.stopIntake());
            driveController.povRight().whileTrue(runHotDogIntake(hotDog, catchSpin, 1000))
                    .whileFalse(stopHotDogIntake(hotDog, catchSpin));
            driveController.povLeft().whileTrue(runHotDogIntake(hotDog, catchSpin, -500))
                    .whileFalse(stopHotDogIntake(hotDog, catchSpin));
        }
        if (hood != null) {
            driveController.povUp().whileTrue(hood.setHoodPosition(15));
            driveController.povRight().whileTrue(hood.setHoodPosition(20));
            driveController.povDown().whileTrue(hood.setHoodPosition(45));
            driveController.povLeft().whileTrue(hood.setHoodPosition(60));
        }
        if (intakeTilt != null) {
            driveController.y().onTrue(intakeTilt.moveIntakeTiltDeltaDeg(5));
            driveController.a().onTrue(intakeTilt.moveIntakeTiltDeltaDeg(-5));
            driveController.povUp().whileTrue(new InstantCommand(() -> intakeTilt.homeIntake()));
            driveController.povRight().whileTrue(intakeTilt.setIntakeTiltSetpointDeg(-20));
            driveController.povDown().whileTrue(intakeTilt.setIntakeTiltSetpointDeg(-45));
            driveController.povLeft().whileTrue(intakeTilt.setIntakeTiltSetpointDeg(-60));
        }
    }

    public Command runHotDogIntake(HotDog hotDog, CatchSubsystem intake, double RPM) {
        return new SequentialCommandGroup(
                Commands.runOnce(() -> logf("***** Test Hot Dog")),
                hotDog.runToSpeed(RPM),
                Commands.waitSeconds(.1),
                Commands.runOnce(() -> logf("***** Test Intake")),
                intake.intakeSpin(RPM));
    }

    public Command stopHotDogIntake(HotDog hotDog, CatchSubsystem intake) {
        return new SequentialCommandGroup(
                Commands.runOnce(() -> logf("*****  Hot Dog Off")),
                hotDog.stop(),
                Commands.runOnce(() -> logf("***** Intake Off")),
                intake.stopIntake());
    }

}

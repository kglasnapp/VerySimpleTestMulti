package frc.robot.subsystems;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Robot;

import static frc.robot.Util.logf;

public class TestLimiterMethods extends SubsystemBase {

    private SlewRateLimiter limiter = new SlewRateLimiter(.5); // Max rate of 3 units/second
    private CommandXboxController driveController;

    public TestLimiterMethods(CommandXboxController drivecontroller) {
        this.driveController = drivecontroller;
    };

    @Override
    public void periodic() {
        double rawInput = driveController.getLeftY(); // Raw joystick input (-1 to 1)
        double limitedOutput = limiter.calculate(rawInput); // Smooth the input
        if (Robot.count % 20 == 0 && Math.abs(limitedOutput) > .1) {
            logf("Input:%.2f Ouput:%.2f", rawInput, limitedOutput);
        }
    }
}

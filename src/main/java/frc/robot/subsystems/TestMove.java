package frc.robot.subsystems;

import static frc.robot.Util.logf;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class TestMove extends SubsystemBase {

    public State state = State.Idle;

    public enum State {
        Idle,
        Moving,
        Homing
    }

    private double target = 0;

    public TestMove() {
    };

    
    public Command MoveToPositionCommand(double angle) {
        return StartMove(angle).until(this::isFinished);
    }

    private Command StartMove(double angle) {
        return run(()->MoveToPosition(angle));
    }

    public boolean isFinished() {
        return state == State.Idle;
    }

    public Command MoveToPositionCommand1(double angle) {
        return runOnce(() -> MoveToPosition(angle)).until(this::isFinished);
    }

    public Command MoveToPositionCommand2(double degrees) {
        return new FunctionalCommand(
                () -> {logf("Init deg:%.2f", degrees);MoveToPosition(degrees);},
                 null,
                (Boolean b) -> {},
                () -> {return target < 0;},
                this);
    }

    public boolean MoveToPosition(double angle) {
        state = State.Moving;
        target = angle;
        logf("Set target:%.2f", target);
        return true;
    }

    public boolean isIdle() {
        return false;
        // return state == State.Idle;
    }

    @Override
    public void periodic() {
        if (state == State.Moving) {
            target--;
            // logf("Test Move Periodic Target:%.2f", target);
            if (target < 0) {
                logf("Test Move Complete");
                state = State.Idle;
            }
        }
    }
}

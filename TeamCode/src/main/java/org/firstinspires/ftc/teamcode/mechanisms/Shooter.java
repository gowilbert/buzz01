package org.firstinspires.ftc.teamcode.mechanisms;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class Shooter implements Mechanism {
    private static final double SHOOT_THROTTLE = 0.75;

    private static final double STOPPER_OPEN_POS = 0.60;
    private static final double STOPPER_BLOCKED_POS = 0.40;

    public final NextMotor shooterMotor = new NextMotor("shooterMotor");
    public final NextServo ballStopperServo = new NextServo("ballStopperServo");

    private boolean shooting = false;

    public Shooter() {
        shooterMotor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
        blockBalls();
    }

    public void toggle() {
        setShooting(!shooting);
    }

    public void setShooting(boolean active) {
        shooting = active;
        ballStopperServo.setPosition(shooting ? STOPPER_OPEN_POS : STOPPER_BLOCKED_POS);
    }

    public void openStopper() {
        shooting = true;
        ballStopperServo.setPosition(STOPPER_OPEN_POS);
    }

    public void blockBalls() {
        shooting = false;
        ballStopperServo.setPosition(STOPPER_BLOCKED_POS);
    }

    public boolean isShooting() {
        return shooting;
    }

    @Override
    public void periodic() {
        // Keep shooter flywheel spinning continuously throughout the match
        shooterMotor.setThrottle(SHOOT_THROTTLE);
        ballStopperServo.setPosition(shooting ? STOPPER_OPEN_POS : STOPPER_BLOCKED_POS);
    }
}
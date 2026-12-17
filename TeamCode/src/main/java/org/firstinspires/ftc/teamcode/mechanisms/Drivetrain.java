package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.Gamepad;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

public class Drivetrain implements Mechanism {
    public final NextMotor frontLeft = new NextMotor("leftFront");
    public final NextMotor frontRight = new NextMotor("rightFront");
    public final NextMotor backLeft = new NextMotor("leftRear");
    public final NextMotor backRight = new NextMotor("rightRear");

    // Max change in power per second (tune based on floor traction & speed)
    private final SlewRateLimiter driveLimiter = new SlewRateLimiter(1.8);
    private final SlewRateLimiter strafeLimiter = new SlewRateLimiter(1.8);
    private final SlewRateLimiter turnLimiter = new SlewRateLimiter(4.0);

    public Drivetrain() {
        frontLeft.setDirection(NextMotor.Direction.FORWARD);
        frontRight.setDirection(NextMotor.Direction.REVERSE);
        backLeft.setDirection(NextMotor.Direction.FORWARD);
        backRight.setDirection(NextMotor.Direction.FORWARD);
        frontLeft.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    public void driveTeleop(Gamepad gamepad1) {
        double y = driveLimiter.calculate(-gamepad1.left_stick_y);
        double x = strafeLimiter.calculate(gamepad1.left_stick_x);
        double rx = turnLimiter.calculate(gamepad1.right_stick_x);

        double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        double fl = (y + x + rx) / denom;
        double bl = (y - x + rx) / denom;
        double fr = (y - x - rx) / denom;
        double br = (y + x - rx) / denom;

        frontLeft.setThrottle(fl);
        frontRight.setThrottle(fr);
        backLeft.setThrottle(bl);
        backRight.setThrottle(br);
    }

    public void stop() {
        driveLimiter.reset(0.0);
        strafeLimiter.reset(0.0);
        turnLimiter.reset(0.0);

        frontLeft.setThrottle(0.0);
        frontRight.setThrottle(0.0);
        backLeft.setThrottle(0.0);
        backRight.setThrottle(0.0);
    }
}
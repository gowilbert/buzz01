package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Z: Tuning: Basic TeleOp")
@Disabled
public class TeleOpDrive extends LinearOpMode {

    // Precision / slow-mode speed multiplier (e.g., 0.45 = 45% power)
    private static final double SLOW_MODE_SCALE = 0.45;

    private DcMotor leftFront;
    private DcMotor rightFront;
    private DcMotor leftRear;
    private DcMotor rightRear;
    private DcMotor intakeMotor;
    private DcMotor transferMotor;
    private DcMotor shooterMotor;
    private DcMotor turretMotor;


    private boolean slowMode = false;
    private boolean lastRightBumperState = false;

    @Override
    public void runOpMode() {
        // Match these names to your Robot Configuration on the Driver Hub / Control Hub
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftRear = hardwareMap.get(DcMotor.class, "leftRear");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightRear = hardwareMap.get(DcMotor.class, "rightRear");

        // Standard mecanum motor direction setup:
        // Left motors face opposite to right motors when mounted symmetrically.
        // Adjust directions if any wheel spins backward for positive power.
        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftRear.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightRear.setDirection(DcMotorSimple.Direction.FORWARD);

        // BRAKE helps stop cleanly when sticks return to neutral
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Run without encoders for responsive TeleOp velocity/duty-cycle control
        setRunMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Map the motor from the REV configuration
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        shooterMotor = hardwareMap.get(DcMotor.class, "shooterMotor");
        turretMotor = hardwareMap.get(DcMotor.class, "turretMotor");

        // Configure motor behavior
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Switch to REVERSE if positive power pushes game pieces away
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addLine("Mecanum TeleOp initialized. Press Play.");
        telemetry.update();

        double intakePower = 0.0;
        double transferPower = 0.0;
        double turretPower = 0.0;

        waitForStart();

        while (opModeIsActive()) {
            // Toggle slow mode cleanly on rising edge of right bumper
            boolean currentRightBumper = gamepad1.right_bumper;
            if (currentRightBumper && !lastRightBumperState) {
                slowMode = !slowMode;
            }
            lastRightBumperState = currentRightBumper;

            // Gamepad Y is -1 when pushed all the way forward, so negate it
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double rotate = gamepad1.right_stick_x;

            // Holonomic mecanum wheel power equations
            double flPower = forward + strafe + rotate;
            double frPower = forward - strafe - rotate;
            double blPower = forward - strafe + rotate;
            double brPower = forward + strafe - rotate;

            // Normalize so the largest magnitude stays <= 1.0 while preserving ratios
            double maxMagnitude = Math.max(
                    1.0,
                    Math.max(
                            Math.max(Math.abs(flPower), Math.abs(frPower)),
                            Math.max(Math.abs(blPower), Math.abs(brPower))
                    )
            );

            flPower /= maxMagnitude;
            frPower /= maxMagnitude;
            blPower /= maxMagnitude;
            brPower /= maxMagnitude;

            // Apply slow-mode scaling if toggled on
            double scale = slowMode ? SLOW_MODE_SCALE : 1.0;
            leftFront.setPower(flPower * scale);
            rightFront.setPower(frPower * scale);
            leftRear.setPower(blPower * scale);
            rightRear.setPower(brPower * scale);

            if (gamepad1.left_bumper) {
                intakePower = 1.0;
                transferPower = 1.0;
            }
            if (gamepad1.left_trigger_pressed) {
                intakePower = -1.0;
                transferPower = -1.0;
            }
            if (gamepad1.x) {
                intakePower = 0.0;
                transferPower = 0.0;
                turretPower = 0.0;
            }
            if (gamepad1.dpad_left) {
                turretPower = -25.0;
            }
            if (gamepad1.dpad_right) {
                turretPower = 25.0;
            }

            // Apply power to motor
            intakeMotor.setPower(intakePower);
            transferMotor.setPower(transferPower);
            turretMotor.setPower(turretPower);

            // Driver telemetry
            telemetry.addData("Slow Mode", slowMode ? "ON (%.0f%%)" : "OFF (100%%)", SLOW_MODE_SCALE * 100);
            telemetry.addData("Inputs", "fwd=%.2f, str=%.2f, rot=%.2f", forward, strafe, rotate);
            telemetry.addData("Motors", "FL=%.2f, FR=%.2f, BL=%.2f, BR=%.2f",
                    leftFront.getPower(), rightFront.getPower(), leftRear.getPower(), rightRear.getPower());
            telemetry.addData("--- INTAKE MOTOR STATUS ---", "");
            telemetry.addData("Intake Motor", "%.2f", intakePower);
            telemetry.addData("Transfer Motor", "%.2f", transferPower);
            telemetry.addData("Turret Motor", "%.2f", turretPower);
            telemetry.update();
        }

        // Ensure all motors stop cleanly when OpMode ends
        stopDrive();
    }

    private void setRunMode(DcMotor.RunMode mode) {
        leftFront.setMode(mode);
        leftRear.setMode(mode);
        rightFront.setMode(mode);
        rightRear.setMode(mode);
    }

    private void stopDrive() {
        leftFront.setPower(0);
        leftRear.setPower(0);
        rightFront.setPower(0);
        rightRear.setPower(0);
    }
}
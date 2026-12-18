package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Servo Tuner", group = "Test")
public class ServoTuner extends LinearOpMode {
    // Change this to match any servo name in your Robot Controller config
    private static final String SERVO_NAME = "ballStopperServo";

    private static final double FINE_STEP = 0.01;
    private static final double COARSE_STEP = 0.05;

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, SERVO_NAME);

        double position = 0.50;
        servo.setPosition(position);

        boolean prevUp = false;
        boolean prevDown = false;
        boolean prevRight = false;
        boolean prevLeft = false;

        telemetry.addData("Status", "Initialized. Press PLAY to tune.");
        telemetry.addData("Servo Name", SERVO_NAME);
        telemetry.addData("Start Position", "%.3f", position);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Fine adjustment (+/- 0.01)
            if (gamepad1.dpad_up && !prevUp) {
                position += FINE_STEP;
            }
            if (gamepad1.dpad_down && !prevDown) {
                position -= FINE_STEP;
            }

            // Coarse adjustment (+/- 0.05)
            if (gamepad1.dpad_right && !prevRight) {
                position += COARSE_STEP;
            }
            if (gamepad1.dpad_left && !prevLeft) {
                position -= COARSE_STEP;
            }

            // Quick presets
            if (gamepad1.a) {
                position = 0.0;
            } else if (gamepad1.x) {
                position = 0.5;
            } else if (gamepad1.y) {
                position = 1.0;
            }

            // Clamp to valid [0.0, 1.0] servo range
            position = Math.max(0.0, Math.min(1.0, position));
            servo.setPosition(position);

            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            prevRight = gamepad1.dpad_right;
            prevLeft = gamepad1.dpad_left;

            telemetry.addData("Servo Name", SERVO_NAME);
            telemetry.addData("Target Position (0-1)", "%.3f", position);
            telemetry.addData("Actual Reported Position", "%.3f", servo.getPosition());
            telemetry.addData("Controls", "D-Pad U/D: ±0.01 | D-Pad R/L: ±0.05 | A/X/Y: 0.0 / 0.5 / 1.0");
            telemetry.update();
        }
    }
}
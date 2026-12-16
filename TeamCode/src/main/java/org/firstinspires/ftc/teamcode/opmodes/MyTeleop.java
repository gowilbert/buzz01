package org.firstinspires.ftc.teamcode.opmodes;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;

@NextTeleop(name = "BioBuzz Teleop")
public class MyTeleop extends NextOpMode {
    private static final Drivetrain drivetrain = new Drivetrain();

    @Override
    public void onInit() {
        telemetry.addData("Start Pose", drivetrain.getPose());
        telemetry.update();
    }

    @Override
    public void onStart() {
        drivetrain.driveFieldCentric(
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x
        ).schedule();
    }

    @Override
    public void onUpdate() {
        if (gamepad1.dpad_up) {
            drivetrain.setHoldWhenIdle(true);
        } else if (gamepad1.dpad_down) {
            drivetrain.setHoldWhenIdle(false);
        }

        telemetry.addData("Hold When Idle", drivetrain.getPose() != null ? "READY" : "INIT");
        telemetry.addData("Pose", drivetrain.getPose());
        telemetry.update();
    }
}

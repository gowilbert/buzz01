package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.robot.Mechanism;

public class Drivetrain implements Mechanism {
    private final Follower follower;
    private boolean holdWhenIdle = true;

    public Drivetrain(HardwareMap hardwareMap) {
        this.follower = Constants.create(hardwareMap);

        if (OpModeStorage.autonomousEndPose != null) {
            follower.setPose(OpModeStorage.autonomousEndPose);
        }
    }

    public Command updateLocalization() {
        return infinite(follower::update);
    }

    public Command driveFieldCentric(
            DoubleSupplier forward,
            DoubleSupplier lateral,
            DoubleSupplier turn
    ) {
        return infinite(() -> {
            follower.update();

            DrivePowers powers = ManualDrive.fieldCentric(
                    forward.getAsDouble(),
                    lateral.getAsDouble(),
                    turn.getAsDouble(),
                    follower.pose().heading()
            );

            if (holdWhenIdle) {
                ManualDrive.driveOrHold(follower, powers);
            } else {
                follower.manual(powers);
            }
        });
    }

    public void setHoldWhenIdle(boolean holdWhenIdle) {
        this.holdWhenIdle = holdWhenIdle;
    }

    public Pose getPose() {
        return follower.pose();
    }

    public Follower getFollower() {
        return follower;
    }
}
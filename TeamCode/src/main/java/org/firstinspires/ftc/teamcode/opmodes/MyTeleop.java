package org.firstinspires.ftc.teamcode.opmodes;


import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;

import static dev.nextftc.units.Units.RotationsPerMinute;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.robot.MyRobot;


import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.robot.triggers.Trigger;

@NextTeleop(name = "Teleop")
public class MyTeleop extends NextOpMode {
    private final MyRobot myRobot;
    public MyTeleop(MyRobot myRobot) {
        super(myRobot);
        this.myRobot = myRobot;

        Scheduler.reset();
    }

    @Override
    public void start() {
        Trigger.Companion.getDefaultEventLoop().clear();

        CommandGamepad gp1 = new CommandGamepad(gamepad1);

        myRobot.init(hardwareMap);
        myRobot.init().schedule();

        myRobot.startDrive(gamepad1);

        // Intake and Transfer
        gp1.leftBumper().onTrue(
                parallel(
                        instant(()->myRobot.getIntake().cycle())
                        , instant(()->myRobot.getTransfer().cycle())));

        // Turret homing & cancel using CommandGamepad (no prevHomeButton needed)
        gp1.y().onTrue(
                instant(() -> myRobot.getTurret().startHoming(Turret.TurnDirection.COUNTER_CLOCKWISE))
        );
        gp1.b().onTrue(
                instant(() -> myRobot.getTurret().cancelHoming())
        );

        // Manual CCW / CW via D-Pad Left / D-Pad Right
        gp1.dpadLeft().whileTrue(
                instant(() -> myRobot.getTurret().turnCounterClockwise())
        );
        gp1.dpadRight().whileTrue(
                instant(() -> myRobot.getTurret().turnClockwise())
        );

        gp1.dpadLeft().onFalse(
                instant(() -> {
                    if (!gamepad1.dpad_right) {
                        myRobot.getTurret().stopManual();
                    }
                })
        );
        gp1.dpadRight().onFalse(
                instant(() -> {
                    if (!gamepad1.dpad_left) {
                        myRobot.getTurret().stopManual();
                    }
                })
        );
    }

    @Override
    public void periodic() {
        if (myRobot.getFollower() != null) {
            Pose pose = myRobot.getFollower().pose();
            telemetry.addData("Pedro X", pose.x());
            telemetry.addData("Pedro Y", pose.y());
            telemetry.addData("Pedro Heading (deg)", Math.toDegrees(pose.heading()));
        } else {
            telemetry.addData("Pedro", "follower is null");
        }

        telemetry.addData("Turret Homed", myRobot.getTurret().isHomed());
        telemetry.addData("Turret Homing Active", myRobot.getTurret().isHoming());
        telemetry.addData("Turret Limit Triggered", myRobot.getTurret().turretLimitSwitch.isTriggered());
        telemetry.addData("Turret Angle (deg)", myRobot.getTurret().getCurrentAngleDeg());
        telemetry.addData("Turret Raw Encoder (deg)", myRobot.getTurret().getRawEncoderDeg());
        telemetry.addData("Turret Zero (deg)", myRobot.getTurret().getZeroAngleDeg());
        telemetry.update();
    }

    @Override
    public void end() {
    }
}
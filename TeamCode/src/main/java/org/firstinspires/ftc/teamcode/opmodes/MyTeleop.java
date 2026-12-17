package org.firstinspires.ftc.teamcode.opmodes;


import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;

import static dev.nextftc.units.Units.RotationsPerMinute;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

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

        gp1.leftBumper().onTrue(
                parallel(
                        instant(()->myRobot.getIntake().cycle())
                        , instant(()->myRobot.getTransfer().cycle())));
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
        telemetry.update();
    }

    @Override
    public void end() {
    }
}
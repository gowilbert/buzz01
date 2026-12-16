package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import com.pedropathing.follower.Follower;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.v2.pedro.PedroMechanism;
import dev.nextftc.v2.pedro.constants.NextMecanum;

import java.util.Set;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class BioBuzzRobot implements NextRobot {
    public final PedroMechanism pedro;
    public final NextMecanum drivetrain;

    public BioBuzzRobot() {
        Follower follower = Constants.create(hardwareMap); // match your Constants method name
        if (OpModeStorage.autonomousEndPose != null) {
            follower.setPose(OpModeStorage.autonomousEndPose);
        }

        this.pedro = new PedroMechanism(follower);
        this.drivetrain = new NextMecanum(pedro);
    }

    @Override
    public Set<Mechanism> getMechanisms() {
        return Set.of(pedro, drivetrain);
    }
}
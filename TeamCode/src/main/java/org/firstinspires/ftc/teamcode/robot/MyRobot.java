package org.firstinspires.ftc.teamcode.robot;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import androidx.annotation.NonNull;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.robot.drive.DriveCommands;
import dev.nextftc.v2.pedro.PedroMechanism;
import org.firstinspires.ftc.teamcode.data.Alliance;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Set;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;

public class MyRobot implements NextRobot {
    private HardwareMap hardwareMap;
    private Follower follower;
    private Alliance alliance;
    private final Drivetrain drivetrain = new Drivetrain();
    private final PedroMechanism pedroMechanism = new PedroMechanism(Constants::create);
    private final Intake intake = new Intake();
    private final Transfer transfer = new Transfer();
    private final Turret turret = new Turret();
    private final Shooter shooter = new Shooter();
    public MyRobot() {
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public void init(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        this.follower = Constants.create(hardwareMap);
    }

    public Follower getFollower() {
        return pedroMechanism.follower();
    }

    public PedroMechanism getPedroMechanism() {
        return pedroMechanism;
    }

    public Intake getIntake() {
        return intake;
    }
    public Transfer getTransfer() {
        return transfer;
    }
    public Turret getTurret() {
        return turret;
    }
    public Shooter getShooter() {
        return shooter;
    }
    public void startDrive(Gamepad gamepad1) {
        DriveCommands.mecanumDrive(
                drivetrain.frontLeft,
                drivetrain.frontRight,
                drivetrain.backLeft,
                drivetrain.backRight,
                gamepad1
        ).schedule();
    }

    public Command init() {
        return parallel(
        );
    }

    public Command launch() {
        return sequential(
        );
    }

    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {

        return Set.of(intake, transfer, turret, shooter, drivetrain, pedroMechanism);

    }
}
package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.measuretypes.AngularVelocity;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static dev.nextftc.units.Units.Inches;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.measuretypes.AngularVelocity;

public class Transfer implements Mechanism {
    NextMotor transferMotor = new NextMotor("transferMotor");

    private TransferState transferState;
    public enum TransferState {
        INWARDS,
        OUTWARDS,
        OFF
    }

    private double power;
    private final double inwardsSpeed = 1.0;
    private final double outwardsSpeed = -1.0;
    private final double offSpeed = 0.0;

    private AngularVelocity speed;
    public Transfer(){
        transferMotor.setDirection(NextMotor.Direction.REVERSE);
        transferState = TransferState.OFF;
        power = offSpeed;
    }

    private void setState(TransferState transferState) {
        this.transferState = transferState;
    }

    public Command setSpeed(TransferState s) {
        return instant(() -> this.setState(s));
    }

    public double getSpeed(){
        return transferMotor.getThrottle();
    }

    public void cycle(){
        if (transferState == TransferState.INWARDS) transferState = TransferState.OUTWARDS;
        else if (transferState == TransferState.OUTWARDS)  transferState = TransferState.OFF;
        else transferState = TransferState.INWARDS;
    }

    @Override
    public void periodic() {
        switch (transferState) {
            case INWARDS:
                transferMotor.setThrottle(inwardsSpeed);
                break;
            case OUTWARDS:
                transferMotor.setThrottle(outwardsSpeed);
                break;
            case OFF:
                transferMotor.setThrottle(offSpeed);
                break;
        }
    }
}
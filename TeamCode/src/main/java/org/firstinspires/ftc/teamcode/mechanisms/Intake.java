package org.firstinspires.ftc.teamcode.mechanisms;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static dev.nextftc.units.Units.Inches;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.measuretypes.AngularVelocity;

public class Intake implements Mechanism {
    NextMotor intakeMotor = new NextMotor("intakeMotor");

    private IntakeState intakeState;
    public enum IntakeState {
        INWARDS,
        OUTWARDS,
        OFF
    }

    private double power;
    private final double inwardsSpeed = 1.0;
    private final double outwardsSpeed = -1.0;
    private final double offSpeed = 0.0;

    private AngularVelocity speed;
    public Intake(){
        intakeMotor.setDirection(NextMotor.Direction.FORWARD);
        intakeState = IntakeState.OFF;
        power = offSpeed;
    }

    private void setState(IntakeState intakeState) {
        this.intakeState = intakeState;
    }

    public Command setSpeed(IntakeState s) {
        return instant(() -> this.setState(s));
    }

    public double getSpeed(){
        return intakeMotor.getThrottle();
    }

    public void cycle(){
        if (intakeState == IntakeState.INWARDS) intakeState = IntakeState.OUTWARDS;
        else if (intakeState == IntakeState.OUTWARDS)  intakeState = IntakeState.OFF;
        else intakeState = IntakeState.INWARDS;
    }

    @Override
    public void periodic() {
        switch (intakeState) {
            case INWARDS:
                intakeMotor.setThrottle(inwardsSpeed);
                break;
            case OUTWARDS:
                intakeMotor.setThrottle(outwardsSpeed);
                break;
            case OFF:
                intakeMotor.setThrottle(offSpeed);
                break;
        }
    }
}
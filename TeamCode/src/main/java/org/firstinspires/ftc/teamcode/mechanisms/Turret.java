package org.firstinspires.ftc.teamcode.mechanisms;

import static dev.nextftc.units.Units.Degrees;

import com.qualcomm.robotcore.hardware.Gamepad;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.sensors.NextDigitalSensor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.measuretypes.Angle;

public class Turret implements Mechanism {
    // Default travel envelope around home (0.0 deg):
    // Clockwise is positive (+), Counter-Clockwise is negative (-)
    public static final double DEFAULT_CW_LIMIT_DEG = 75.0;
    public static final double DEFAULT_CCW_LIMIT_DEG = 675.0;

    private static final double MANUAL_SPEED = 0.35;
    private static final double HOMING_SPEED = 0.20;

    // Flip to -1.0 if raw encoder degrees decrease as the turret moves Clockwise (+)
    private static final double ANGLE_SIGN = 1.0;

    // Multiplier to convert reported encoder delta degrees into real turret degrees.
    // Set to actualTurretDeg / reportedDeltaDeg once calibrated (80:1 total reduction:
    // 4:1 * 3:1 cartridges = 12:1 gearbox, 200T / 30T spur gears = 6.67:1).
    private static final double MOTOR_ENCODER_CPR = 28.0;
    private static final double TOTAL_GEAR_RATIO = 80.0;
    private static final double ANGLE_SCALE =
            360.0 / (MOTOR_ENCODER_CPR * TOTAL_GEAR_RATIO * Math.toDegrees(1.0));

    public enum TurnDirection {
        CLOCKWISE(+1.0),
        COUNTER_CLOCKWISE(-1.0);

        public final double throttleSign;

        TurnDirection(double throttleSign) {
            this.throttleSign = throttleSign;
        }
    }

    public final NextMotor turretMotor = new NextMotor("turretMotor");
    public final NextDigitalSensor turretLimitSwitch = new NextDigitalSensor("turretLimitSwitch");

    private double maxCwAngleDeg = DEFAULT_CW_LIMIT_DEG;
    private double minCcwAngleDeg = -DEFAULT_CCW_LIMIT_DEG;

    private boolean homed = false;
    private boolean homingActive = false;
    private TurnDirection homingDirection = TurnDirection.COUNTER_CLOCKWISE;

    private double zeroAngleDeg = 0.0;
    private double currentAngleDeg = 0.0;

    public Turret() {
        turretMotor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Configures the positive (Clockwise) travel limit in degrees from home (0.0 deg).
     */
    public void setMaxCwAngleDeg(double cwLimitDeg) {
        this.maxCwAngleDeg = Math.abs(cwLimitDeg);
    }

    public double getMaxCwAngleDeg() {
        return maxCwAngleDeg;
    }

    /**
     * Configures the negative (Counter-Clockwise) travel magnitude in degrees from home (0.0 deg),
     * stored internally as a negative angle (e.g., 675.0 -> -675.0 deg).
     */
    public void setMaxCcwTravelDeg(double ccwMagnitudeDeg) {
        this.minCcwAngleDeg = -Math.abs(ccwMagnitudeDeg);
    }

    public double getMinCcwAngleDeg() {
        return minCcwAngleDeg;
    }

    /**
     * Starts homing toward the magnetic limit switch in the specified rotational direction.
     */
    public void startHoming(TurnDirection directionTowardSwitch) {
        if (turretLimitSwitch.isTriggered()) {
            completeHoming();
            return;
        }
        homingDirection = (directionTowardSwitch != null)
                ? directionTowardSwitch
                : TurnDirection.COUNTER_CLOCKWISE;
        homed = false;
        homingActive = true;
    }

    public void cancelHoming() {
        homingActive = false;
        turretMotor.setThrottle(0.0);
    }

    public boolean isHomed() {
        return homed;
    }

    public boolean isHoming() {
        return homingActive;
    }

    public double getZeroAngleDeg() {
        return zeroAngleDeg;
    }

    public double getCurrentAngleDeg() {
        return currentAngleDeg;
    }

    public double getRawEncoderDeg() {
        return readEncoderAngleDeg();
    }

    public void turnClockwise() {
        turn(TurnDirection.CLOCKWISE);
    }

    public void turnCounterClockwise() {
        turn(TurnDirection.COUNTER_CLOCKWISE);
    }

    public void turn(TurnDirection direction) {
        homingActive = false;
        double command = direction.throttleSign * MANUAL_SPEED;

        if (homed && !isWithinTravelLimits(direction)) {
            turretMotor.setThrottle(0.0);
            return;
        }
        turretMotor.setThrottle(command);
    }

    public void stopManual() {
        if (!homingActive) {
            turretMotor.setThrottle(0.0);
        }
    }

    /**
     * Manual control using D-Pad Right -> Clockwise (+), D-Pad Left -> Counter-Clockwise (-).
     */
    public void updateManual(Gamepad gamepad) {
        boolean cwHeld = gamepad.dpad_right;
        boolean ccwHeld = gamepad.dpad_left;

        if (cwHeld && !ccwHeld) {
            turnClockwise();
        } else if (ccwHeld && !cwHeld) {
            turnCounterClockwise();
        } else if (!homingActive) {
            turretMotor.setThrottle(0.0);
        }
    }

    @Override
    public void periodic() {
        if (homingActive) {
            if (turretLimitSwitch.isTriggered()) {
                completeHoming();
            } else {
                turretMotor.setThrottle(homingDirection.throttleSign * HOMING_SPEED);
            }
            return;
        }

        if (homed) {
            double deltaDeg = readEncoderAngleDeg() - zeroAngleDeg;
            currentAngleDeg = ANGLE_SIGN * deltaDeg * ANGLE_SCALE;

            // Enforce soft limits continuously in periodic() as well
            if (currentAngleDeg >= maxCwAngleDeg && turretMotor.getThrottle() > 0.0) {
                turretMotor.setThrottle(0.0);
            } else if (currentAngleDeg <= minCcwAngleDeg && turretMotor.getThrottle() < 0.0) {
                turretMotor.setThrottle(0.0);
            }
        }
    }

    private double readEncoderAngleDeg() {
        Angle pos = turretMotor.getEncoderPosition();
        return pos.into(Degrees);
    }

    private void completeHoming() {
        turretMotor.setThrottle(0.0);
        homingActive = false;
        homed = true;
        zeroAngleDeg = readEncoderAngleDeg();
        currentAngleDeg = 0.0;
    }

    private boolean isWithinTravelLimits(TurnDirection direction) {
        if (direction == TurnDirection.CLOCKWISE && currentAngleDeg >= maxCwAngleDeg) {
            return false;
        }
        if (direction == TurnDirection.COUNTER_CLOCKWISE && currentAngleDeg <= minCcwAngleDeg) {
            return false;
        }
        return true;
    }
}
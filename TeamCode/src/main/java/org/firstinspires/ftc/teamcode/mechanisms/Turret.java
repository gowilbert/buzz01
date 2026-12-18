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
    public static final double TOTAL_TRAVEL_RANGE_DEG = 600.0;
    public static final double DEFAULT_CCW_LIMIT_DEG = -140.0;
    public static final double DEFAULT_CW_LIMIT_DEG = DEFAULT_CCW_LIMIT_DEG + TOTAL_TRAVEL_RANGE_DEG; // +535.0 deg

    private static final double MANUAL_SPEED = 0.35;
    private static final double HOMING_SPEED = 0.20;
    private static final double CW_CAL_SPEED = 0.14;

    // Flip to -1.0 if raw encoder degrees decrease as the turret moves Clockwise (+)
    private static final double ANGLE_SIGN = 1.0;

    // Multiplier to convert reported encoder delta degrees into real turret degrees.
    // Scaled from 180.0 deg CW physical test reading 154.125 deg (80:1 total reduction:
    // 4:1 * 3:1 cartridges = 12:1 gearbox, 200T / 30T spur gears = 6.67:1).
    private static final double MOTOR_ENCODER_CPR = 28.0;
    private static final double TOTAL_GEAR_RATIO = 80.0;
    private static final double ANGLE_SCALE = 0.00326909; // calibration result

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
    private double minCcwAngleDeg = DEFAULT_CCW_LIMIT_DEG;

    private boolean homed = false;
    private boolean homingActive = false;
    private TurnDirection homingDirection = TurnDirection.COUNTER_CLOCKWISE;

    private double zeroAngleDeg = 0.0;
    private double currentAngleDeg = 0.0;

    // 360-degree CW calibration state (run after homing CCW with Y)
    private boolean cwCalActive = false;
    private boolean prevCalButtonPressed = false;
    private double cwCalStartEncoderDeg = 0.0;
    private double cwCalStartAngleDeg = 0.0;
    private double lastMeasuredEncoderDeltaDeg = 0.0;
    private double lastComputedAngleScale = ANGLE_SCALE;
    private String cwCalStatus = "Ready: press Y to home CCW, then press X for 360 deg CW cal";

    public Turret() {
        turretMotor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Configures the positive (Clockwise) travel limit in degrees from home (0.0 deg).
     */
    public void setMaxCwAngleDeg(double cwLimitDeg) {
        this.maxCwAngleDeg = cwLimitDeg;
    }

    public double getMaxCwAngleDeg() {
        return maxCwAngleDeg;
    }

    /**
     * Configures the negative (Counter-Clockwise) travel magnitude in degrees from home (0.0 deg),
     * stored internally as a negative angle (e.g., 140.0 -> -140.0 deg).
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
        cwCalActive = false;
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

    /**
     * Starts a 360-degree CW calibration sweep after homing has completed.
     */
    public void startCw360Calibration() {
        if (!homed || homingActive) {
            cwCalStatus = "Home with Y (CCW) first before starting 360 deg CW calibration";
            return;
        }
        cwCalStartEncoderDeg = readEncoderAngleDeg();
        cwCalStartAngleDeg = currentAngleDeg;
        cwCalActive = true;
        cwCalStatus = "Sweeping 360 deg CW...";
    }

    public void cancelCw360Calibration() {
        cwCalActive = false;
        turretMotor.setThrottle(0.0);
        cwCalStatus = "CW 360 calibration cancelled";
    }

    public boolean isHomed() {
        return homed;
    }

    public boolean isHoming() {
        return homingActive;
    }

    public boolean isCwCalActive() {
        return cwCalActive;
    }

    public String getCwCalStatus() {
        return cwCalStatus;
    }

    public double getLastMeasuredEncoderDeltaDeg() {
        return lastMeasuredEncoderDeltaDeg;
    }

    public double getLastComputedAngleScale() {
        return lastComputedAngleScale;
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
        cwCalActive = false;
        double command = direction.throttleSign * MANUAL_SPEED;

        if (homed && !isWithinTravelLimits(direction)) {
            turretMotor.setThrottle(0.0);
            return;
        }
        turretMotor.setThrottle(command);
    }

    public void stopManual() {
        if (!homingActive && !cwCalActive) {
            turretMotor.setThrottle(0.0);
        }
    }

    /**
     * Manual control:
     * - Y: home CCW toward magnetic limit switch
     * - X: start 360 deg CW calibration after homing
     * - D-Pad Right: jog Clockwise (+)
     * - D-Pad Left: jog Counter-Clockwise (-)
     */
    public void updateManual(Gamepad gamepad) {
        if (gamepad.y) {
            startHoming(TurnDirection.COUNTER_CLOCKWISE);
        }

        boolean calButtonPressed = gamepad.x;
        if (calButtonPressed && !prevCalButtonPressed) {
            startCw360Calibration();
        }
        prevCalButtonPressed = calButtonPressed;

        if (homingActive || cwCalActive) {
            return;
        }

        boolean cwHeld = gamepad.dpad_right;
        boolean ccwHeld = gamepad.dpad_left;

        if (cwHeld && !ccwHeld) {
            turnClockwise();
        } else if (ccwHeld && !cwHeld) {
            turnCounterClockwise();
        } else {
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
        }

        if (cwCalActive) {
            updateCw360Calibration();
            return;
        }

        if (homed) {
            // Enforce soft limits continuously in periodic() during normal operation
            if (currentAngleDeg >= maxCwAngleDeg && turretMotor.getThrottle() > 0.0) {
                turretMotor.setThrottle(0.0);
            } else if (currentAngleDeg <= minCcwAngleDeg && turretMotor.getThrottle() < 0.0) {
                turretMotor.setThrottle(0.0);
            }
        }
    }

    private void updateCw360Calibration() {
        double encoderDeltaDeg = Math.abs(readEncoderAngleDeg() - cwCalStartEncoderDeg);
        double scaledTravelDeg = Math.abs(currentAngleDeg - cwCalStartAngleDeg);

        if (scaledTravelDeg >= 360.0) {
            turretMotor.setThrottle(0.0);
            cwCalActive = false;
            lastMeasuredEncoderDeltaDeg = encoderDeltaDeg;
            if (encoderDeltaDeg > 0.0) {
                lastComputedAngleScale = 360.0 / encoderDeltaDeg;
            }
            cwCalStatus = "Complete: copy Computed ANGLE_SCALE";
        } else {
            turretMotor.setThrottle(TurnDirection.CLOCKWISE.throttleSign * CW_CAL_SPEED);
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
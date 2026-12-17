package org.firstinspires.ftc.teamcode.mechanisms;

public class SlewRateLimiter {
    private final double rateLimit; // max change per second
    private double prevVal = 0.0;
    private long prevTimeNs = System.nanoTime();

    public SlewRateLimiter(double rateLimit) {
        this.rateLimit = rateLimit;
    }

    public double calculate(double input) {
        long now = System.nanoTime();
        double dt = Math.max((now - prevTimeNs) / 1e9, 0.0);
        prevTimeNs = now;

        // Bypass the slew limit when decelerating (heading toward 0) or reversing through 0
        if (Math.abs(input) < Math.abs(prevVal) || (input * prevVal < 0)) {
            prevVal = input;
            return prevVal;
        }

        // Apply the slew limit when accelerating away from 0
        double maxDelta = rateLimit * dt;
        double delta = input - prevVal;

        if (delta > maxDelta) {
            prevVal += maxDelta;
        } else if (delta < -maxDelta) {
            prevVal -= maxDelta;
        } else {
            prevVal = input;
        }
        return prevVal;
    }

    public void reset(double value) {
        prevVal = value;
        prevTimeNs = System.nanoTime();
    }
}
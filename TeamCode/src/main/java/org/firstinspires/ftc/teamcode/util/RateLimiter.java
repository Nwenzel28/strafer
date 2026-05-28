package org.firstinspires.ftc.teamcode.util;

public class RateLimiter {
    private double maxRate;
    private double currentValue = 0.0;

    public RateLimiter(double maxRate) {
        this.maxRate = maxRate;
    }

    public double calculate(double target, double dt) {
        double maxChange = maxRate * dt;
        if (target > currentValue + maxChange) {
            currentValue += maxChange;
        } else if (target < currentValue - maxChange) {
            currentValue -= maxChange;
        } else {
            currentValue = target;
        }
        return currentValue;
    }
    
    // Helpful if you need to instantly stop the robot and reset the limits
    public void reset(double value) {
        currentValue = value;
    }
}
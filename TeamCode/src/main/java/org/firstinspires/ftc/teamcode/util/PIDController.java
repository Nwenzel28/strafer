package org.firstinspires.ftc.teamcode.util;

public class PIDController {
    private double kP, kI, kD;
    private double integralSum = 0.0;
    private double lastError = 0.0;

    public PIDController(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }

    public double calculate(double error, double dt) {
        // Prevent division by zero on the very first loop
        if (dt == 0) dt = 0.001; 

        double derivative = (error - lastError) / dt;
        integralSum += error * dt;
        lastError = error;
        
        return (error * kP) + (integralSum * kI) + (derivative * kD);
    }
    
    public void reset() {
        integralSum = 0.0;
        lastError = 0.0;
    }
}
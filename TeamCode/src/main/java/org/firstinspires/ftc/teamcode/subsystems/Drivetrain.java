package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

// NEW IMPORT FOR CURRENT SENSING
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

// Import our custom math utilities
import org.firstinspires.ftc.teamcode.util.PIDController;
import org.firstinspires.ftc.teamcode.util.RateLimiter;

public class Drivetrain {
    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    
    // The Pinpoint Driver
    private GoBildaPinpointDriver pinpoint;

    // Encapsulated Control Variables
    private enum DriveState { MANUAL_DRIVE, SNAP_TO_HEADING }
    private DriveState currentState = DriveState.MANUAL_DRIVE;
    private double targetHeading = 0.0;
    
    private RateLimiter yLimiter = new RateLimiter(5.0); 
    private RateLimiter xLimiter = new RateLimiter(5.0);
    private RateLimiter rxLimiter = new RateLimiter(6.0);
    private PIDController headingPID = new PIDController(1.2, 0.0, 0.05);
    private ElapsedTime timer = new ElapsedTime();

    // NEW: Current limiting threshold
    private final double MAX_MOTOR_AMPS = 4.0;

    public Drivetrain(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize the Pinpoint
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        
        // These setup the odometry pods, but must be called even if you are just using it as an IMU
        pinpoint.setOffsets(0.0, 0.0); 
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        
        // Calibrate the IMU and reset the heading to zero
        pinpoint.resetPosAndIMU();
    }

    public void resetTimer() {
        timer.reset();
    }

    /**
     * NEW: Safely applies power to a motor while preventing it from exceeding our amp limit.
     */
    private void setLimitedPower(DcMotorEx motor, double targetPower) {
        double currentDraw = motor.getCurrent(CurrentUnit.AMPS);

        if (currentDraw > MAX_MOTOR_AMPS) {
            double scaleFactor = MAX_MOTOR_AMPS / currentDraw;
            motor.setPower(targetPower * scaleFactor);
        } else {
            motor.setPower(targetPower);
        }
    }

    public void updateTeleOp(Gamepad gamepad, Telemetry telemetry) {
        double dt = timer.seconds();
        timer.reset();
        
        // CRITICAL: You must call update() on the pinpoint every single loop 
        // so it can calculate the new math before you ask it for the heading!
        pinpoint.update();

        // 1. Read Inputs
        double rawY = -gamepad.left_stick_y;
        double rawX = gamepad.left_stick_x;
        double rawRx = gamepad.right_stick_x;

        rawY = Math.pow(rawY, 3);
        rawX = Math.pow(rawX, 3);
        rawRx = Math.pow(rawRx, 3);

        double y = yLimiter.calculate(rawY, dt);
        double x = xLimiter.calculate(rawX, dt);
        double rx = rxLimiter.calculate(rawRx, dt);
        
        double speedMultiplier = gamepad.right_bumper ? 0.3 : 1.0;

        // Reset the Pinpoint IMU if the driver hits Options
        if (gamepad.options) pinpoint.resetPosAndIMU();
        
        // The Pinpoint returns heading in Radians natively, so we just grab it directly
        double botHeading = pinpoint.getHeading();

        // 2. FSM Logic
        if (Math.abs(rawRx) > 0.05) currentState = DriveState.MANUAL_DRIVE;

        if (gamepad.dpad_up) { targetHeading = 0.0; currentState = DriveState.SNAP_TO_HEADING; } 
        else if (gamepad.dpad_left) { targetHeading = Math.PI / 2; currentState = DriveState.SNAP_TO_HEADING; } 
        else if (gamepad.dpad_down) { targetHeading = Math.PI; currentState = DriveState.SNAP_TO_HEADING; } 
        else if (gamepad.dpad_right) { targetHeading = -Math.PI / 2; currentState = DriveState.SNAP_TO_HEADING; }

        switch (currentState) {
            case MANUAL_DRIVE: 
                break;
            case SNAP_TO_HEADING:
                double headingError = getAngleDifference(targetHeading, botHeading);
                rx = headingPID.calculate(headingError, dt);
                break;
        }

        // 3. Kinematics
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
        rotX = rotX * 1.1; 

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        
        // Calculate the raw target powers
        double flPower = ((rotY + rotX + rx) / denominator) * speedMultiplier;
        double blPower = ((rotY - rotX + rx) / denominator) * speedMultiplier;
        double frPower = ((rotY - rotX - rx) / denominator) * speedMultiplier;
        double brPower = ((rotY + rotX - rx) / denominator) * speedMultiplier;

        // NEW: Send calculated power through our custom current limiter
        setLimitedPower(frontLeft, flPower);
        setLimitedPower(backLeft, blPower);
        setLimitedPower(frontRight, frPower);
        setLimitedPower(backRight, brPower);

        // 4. Telemetry
        telemetry.addData("Drive State", currentState);
        telemetry.addData("Pinpoint Heading", Math.toDegrees(botHeading));
        telemetry.addData("Drive Loop (ms)", Math.round(dt * 1000));
        
        // Optional: Watch your amp draw live
        telemetry.addData("FL Amps", "%.2f", frontLeft.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("FR Amps", "%.2f", frontRight.getCurrent(CurrentUnit.AMPS));
    }

    private double getAngleDifference(double target, double current) {
        double error = target - current;
        while (error > Math.PI) error -= 2 * Math.PI;
        while (error <= -Math.PI) error += 2 * Math.PI;
        return error;
    }
}
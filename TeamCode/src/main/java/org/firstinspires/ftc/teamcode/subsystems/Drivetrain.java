package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Import our custom math utilities
import org.firstinspires.ftc.teamcode.util.PIDController;
import org.firstinspires.ftc.teamcode.util.RateLimiter;

public class Drivetrain {
    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private IMU imu;

    // Encapsulated Control Variables
    private enum DriveState { MANUAL_DRIVE, SNAP_TO_HEADING }
    private DriveState currentState = DriveState.MANUAL_DRIVE;
    private double targetHeading = 0.0;
    
    private RateLimiter yLimiter = new RateLimiter(3.0); 
    private RateLimiter xLimiter = new RateLimiter(3.0);
    private RateLimiter rxLimiter = new RateLimiter(4.0);
    private PIDController headingPID = new PIDController(1.2, 0.0, 0.05);
    private ElapsedTime timer = new ElapsedTime();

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

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)); 
        imu.initialize(parameters);
    }

    // Call this immediately after waitForStart() in the OpMode
    public void resetTimer() {
        timer.reset();
    }

    public void updateTeleOp(Gamepad gamepad, Telemetry telemetry) {
        double dt = timer.seconds();
        timer.reset();

        // 1. Read Inputs (using cubing for better micro-control)
        double rawY = -gamepad.left_stick_y;
        double rawX = gamepad.left_stick_x;
        double rawRx = gamepad.right_stick_x;

        // Cube Inputs
        rawY = Math.pow(rawY, 3);
        rawX = Math.pow(rawX, 3);
        rawRx = Math.pow(rawRx, 3);

        //Rate Limiter
        double y = yLimiter.calculate(rawY, dt);
        double x = xLimiter.calculate(rawX, dt);
        double rx = rxLimiter.calculate(rawRx, dt);
        
        //Slow Mode
        double speedMultiplier = gamepad.right_bumper ? 0.3 : 1.0;

        if (gamepad.options) imu.resetYaw();
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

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
        frontLeft.setPower(((rotY + rotX + rx) / denominator) * speedMultiplier);
        backLeft.setPower(((rotY - rotX + rx) / denominator) * speedMultiplier);
        frontRight.setPower(((rotY - rotX - rx) / denominator) * speedMultiplier);
        backRight.setPower(((rotY + rotX - rx) / denominator) * speedMultiplier);

        // 4. Telemetry
        telemetry.addData("Drive State", currentState);
        telemetry.addData("Drive Loop (ms)", Math.round(dt * 1000));
    }

    private double getAngleDifference(double target, double current) {
        double error = target - current;
        while (error > Math.PI) error -= 2 * Math.PI;
        while (error <= -Math.PI) error += 2 * Math.PI;
        return error;
    }
}
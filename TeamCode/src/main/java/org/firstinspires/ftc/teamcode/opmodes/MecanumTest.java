package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Mecanum Test (Diagnostic)")
public class MecanumTest extends LinearOpMode {

    private DcMotorEx frontLeft, backLeft, frontRight, backRight;

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize motors matching the names in your Drivetrain class
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        // Reverse left side motors so forward joystick = forward robot
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        // Set all motors to brake mode when power is 0
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Ready! Press Play.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Raw stick inputs
            double y = -gamepad1.left_stick_y;  // Forward/Backward
            double x = gamepad1.left_stick_x;   // Strafe Right/Left
            double rx = gamepad1.right_stick_x; // Turn Right/Left

            // Standard Mecanum Kinematics Math
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double flPower = (y + x + rx) / denominator;
            double blPower = (y - x + rx) / denominator;
            double frPower = (y - x - rx) / denominator;
            double brPower = (y + x - rx) / denominator;

            // Send power to the hardware
            frontLeft.setPower(flPower);
            backLeft.setPower(blPower);
            frontRight.setPower(frPower);
            backRight.setPower(brPower);

            // DIAGNOSTIC TELEMETRY
            // Watch these numbers on your Driver Station phone!
            telemetry.addData("FL Power Target", "%.2f", flPower);
            telemetry.addData("BL Power Target", "%.2f", blPower);
            telemetry.addData("FR Power Target", "%.2f", frPower);
            telemetry.addData("BR Power Target", "%.2f", brPower);
            telemetry.update();
        }
    }
}
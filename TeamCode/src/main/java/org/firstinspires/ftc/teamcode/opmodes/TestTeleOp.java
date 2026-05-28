package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

@TeleOp(name="Test TeleOp")
public class TestTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize the whole robot
        Robot robot = new Robot(hardwareMap);

        telemetry.addData("Status", "Ready.");
        telemetry.update();

        waitForStart();

        // Reset the drivetrain timer right as the match starts
        // This prevents the robot from jerking due to a massive initial time gap
        robot.drive.resetTimer();

        if (isStopRequested()) return;

        // The Main Loop
        while (opModeIsActive()) {
            
            // Clear the bulk cache for incredibly fast loop times
            robot.clearCache();

            // Tell the drivetrain to read the gamepad and drive itself
            robot.drive.updateTeleOp(gamepad1, telemetry);

            // Push telemetry updates to the driver station
            telemetry.update();
        }
    }
}
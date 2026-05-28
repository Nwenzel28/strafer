package org.firstinspires.ftc.teamcode;

// NEW IMPORTS FOR BULK CACHING
import com.qualcomm.hardware.lynx.LynxModule;
import java.util.List;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

@TeleOp(name = "Main TeleOp")
public class TestTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        
        // =========================================================
        // 1. BULK CACHING INITIALIZATION
        // Get all REV Hubs (Control Hub + Expansion Hub) 
        // =========================================================
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        
        // Set them to MANUAL mode. This means we are responsible 
        // for telling the cache when to clear and grab new data.
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Initialize your drivetrain and subsystems
        Drivetrain drivetrain = new Drivetrain(hardwareMap);

        telemetry.addLine("Bulk Caching Enabled. Ready to start!");
        telemetry.update();

        waitForStart();
        drivetrain.resetTimer();

        while (opModeIsActive()) {
            
            // =========================================================
            // 2. CLEAR THE CACHE (CRITICAL)
            // You MUST do this at the very top of your loop every time.
            // If you forget this, your robot will be driving blind 
            // using old sensor data from the past!
            // =========================================================
            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }

            // ---------------------------------------------------------
            // 3. NORMAL ROBOT CODE
            // Because caching is on, when your Drivetrain calls 
            // motor.getCurrent(), it reads instantly from memory!
            // ---------------------------------------------------------
            drivetrain.updateTeleOp(gamepad1, telemetry);
            
            // Update telemetry
            telemetry.update();
        }
    }
}
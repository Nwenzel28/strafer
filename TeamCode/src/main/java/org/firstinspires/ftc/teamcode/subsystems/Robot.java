package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;

public class Robot {
    // Subsystem instances
    public Drivetrain drive;
    
    // Hardware components global to the robot
    private List<LynxModule> hubs;

    public Robot(HardwareMap hardwareMap) {
        // 1. Setup Bulk Caching globally
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // 2. Initialize Subsystems
        drive = new Drivetrain(hardwareMap);
    }

    // Must be called once per loop in your OpMode
    public void clearCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }
}
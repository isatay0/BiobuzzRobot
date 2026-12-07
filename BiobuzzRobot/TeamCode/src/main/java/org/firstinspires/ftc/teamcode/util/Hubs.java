package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

/**
 * BULK READS: the single easiest way to make every control loop in the robot better.
 *
 * Without bulk reads, EVERY getVelocity() / getCurrentPosition() is a separate USB/RS485 message
 * to the hub (~2-3 ms each). 6 encoder reads = ~15 ms per loop.
 * With bulk reads, the hub sends ALL its motor data in ONE message per loop.
 *
 * Faster loops = the flywheel PIDF, heading PID and path follower all react sooner = better.
 *
 * MANUAL mode: we clear the cache ourselves once at the start of every loop (RobotOpMode does it),
 * so every read in that loop comes from the same fresh snapshot.
 * (I2C devices like the Pinpoint are NOT bulk read; they are separate, fast I2C reads.)
 */
public class Hubs {
    private final List<LynxModule> hubs;

    public Hubs(HardwareMap hardwareMap) {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    /** Call once at the START of every loop, before reading any motor. */
    public void clearCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    public int count() { return hubs.size(); }
}

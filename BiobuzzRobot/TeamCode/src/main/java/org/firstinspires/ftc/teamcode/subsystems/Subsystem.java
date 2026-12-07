package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Every mechanism class implements this. It's the "contract" that makes the robot scalable:
 * Robot.java can update/stop/report ANY subsystem the same way, so adding a new mechanism never
 * means rewriting the OpModes.
 *
 * The golden rule of our code: OpModes SAY WHAT they want ("shoot", "intake at 80%"), subsystems
 * decide HOW (which motor, which power, which PID). OpModes never touch a DcMotor directly.
 */
public interface Subsystem {
    /** Called once per loop: run control loops, write motor powers / servo positions. */
    void update();

    /** Safe state: all motors 0. Called when the OpMode stops. */
    void stop();

    /** A few lines for the Driver Hub. Keep it short: telemetry slows the loop. */
    void addTelemetry(Telemetry telemetry);
}

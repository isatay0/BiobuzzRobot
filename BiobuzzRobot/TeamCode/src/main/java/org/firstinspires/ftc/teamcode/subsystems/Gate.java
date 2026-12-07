package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * GATE - a servo that blocks balls from reaching the flywheel until we want to shoot.
 *
 * Servo positions are numbers 0..1 across the servo's range. Our goBILDA servo with a 500-2500 us
 * pulse range covers 300 degrees, so 0.1 = 30 degrees.
 *   CLOSED 0.20 (from our old code), OPEN = 90 deg further = 0.20 + 90/300 = 0.50.
 * Find the exact numbers with "TUNE: Servo Positions" and paste them here.
 *
 * Servos can't tell us where they are, so we time it: isFullyOpen() turns true OPEN_TIME_SEC after
 * the open command. The shooter waits for that before feeding (a ball hitting a half-open gate jams).
 */
@Configurable
public class Gate implements Subsystem {
    public static double CLOSED = 0.20;
    public static double OPEN = 0.50;
    public static double OPEN_TIME_SEC = 0.15;   // how long the servo takes to swing open

    private final ServoImplEx servo;
    private boolean open = false;
    private long changedAtNanos = System.nanoTime();

    public Gate(HardwareMap hw) {
        servo = hw.tryGet(ServoImplEx.class, RobotConfig.GATE);
        if (servo != null) {
            servo.setDirection(Servo.Direction.FORWARD);
            servo.setPwmRange(new PwmControl.PwmRange(RobotConfig.GATE_PWM_MIN_US, RobotConfig.GATE_PWM_MAX_US));
            // The servo does NOT move here: servos only move after START (rule-safe), when
            // update() first sends a position.
        }
    }

    public void open() { set(true); }

    public void close() { set(false); }

    public void set(boolean wantOpen) {
        if (wantOpen != open) changedAtNanos = System.nanoTime();
        open = wantOpen;
    }

    public boolean isOpen() { return open; }

    /** true when the servo has had enough time to physically get to OPEN. */
    public boolean isFullyOpen() {
        return open && (System.nanoTime() - changedAtNanos) / 1e9 >= OPEN_TIME_SEC;
    }

    @Override
    public void update() {
        // Read OPEN/CLOSED every loop: changing them in Panels moves the servo immediately.
        if (servo != null) servo.setPosition(open ? OPEN : CLOSED);
    }

    @Override
    public void stop() {
        close();
        update();
    }

    public boolean available() { return servo != null; }

    @Override
    public void addTelemetry(Telemetry t) {
        t.addData("Gate", servo == null ? "NOT CONFIGURED (" + RobotConfig.GATE + ")" : open ? "OPEN" : "closed");
    }
}

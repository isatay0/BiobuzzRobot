package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * FLOWER OPENER - one servo with two positions: OPEN and CLOSED.
 *
 * TeleOp: RIGHT STICK BUTTON switches between them. Auto: see ScoringAuto.OPEN_FLOWER_AT_PICKUP.
 *
 * !!! OPEN / CLOSED below are placeholders. Find the real numbers with "TUNE: Servo Positions"
 * (choose "flower", move it with the D-pad, write down both numbers) and paste them here. If the
 * servo buzzes while still, it is pushing against something: back off 0.01-0.02.
 *
 * The servo does NOT move at all until the first open/close/toggle command: a wrong placeholder
 * number can't make it jam against the mechanism the moment you press START.
 */
@Configurable
public class FlowerOpener implements Subsystem {
    public static double CLOSED = 0.30;   // TODO measure with TUNE: Servo Positions
    public static double OPEN = 0.70;     // TODO measure with TUNE: Servo Positions

    private final Servo servo;
    private boolean open = false;
    private boolean commanded = false;   // false = never told to move: send nothing

    public FlowerOpener(HardwareMap hw) {
        servo = hw.tryGet(Servo.class, RobotConfig.FLOWER);
    }

    public void open() { open = true; commanded = true; }

    public void close() { open = false; commanded = true; }

    /** OPEN -> CLOSED, CLOSED -> OPEN. (The first press opens it.) */
    public void toggle() { open = !open; commanded = true; }

    public boolean isOpen() { return open; }

    public boolean available() { return servo != null; }

    @Override
    public void update() {
        // Read OPEN/CLOSED every loop: changing them in Panels moves the servo immediately.
        if (servo != null && commanded) servo.setPosition(open ? OPEN : CLOSED);
    }

    @Override
    public void stop() {
        // Leave it where it is: a sudden move at the end of a match could drop a flower.
    }

    @Override
    public void addTelemetry(Telemetry t) {
        t.addData("Flower opener", servo == null ? "NOT CONFIGURED (" + RobotConfig.FLOWER + ")" : open ? "OPEN" : "closed");
    }
}

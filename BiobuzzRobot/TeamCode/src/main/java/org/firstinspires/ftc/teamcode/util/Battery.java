package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Battery voltage, smoothed.
 *
 * Why we care: a motor at "power 0.5" really gets 50% of the BATTERY voltage. 0.5 on a fresh
 * 13.5 V battery spins faster than 0.5 on a tired 12.0 V one. The flywheel feedforward multiplies
 * by NOMINAL_VOLTAGE / voltage so the same power command means the same speed all match long.
 *
 * Reading the voltage is a slow hub call, so we only read it every READ_PERIOD_SEC and smooth it
 * (it dips for a moment whenever the drive accelerates).
 */
public class Battery {
    public static final double NOMINAL_VOLTAGE = 12.0;
    public static double READ_PERIOD_SEC = 0.25;

    private VoltageSensor sensor;
    private double volts = NOMINAL_VOLTAGE;
    private long nextReadNanos = 0;

    public Battery(HardwareMap hardwareMap) {
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double v = s.getVoltage();
            if (v > 6) {          // a hub with no battery reports ~0
                sensor = s;
                volts = v;
                break;
            }
        }
    }

    public void update() {
        if (sensor == null) return;
        long now = System.nanoTime();
        if (now < nextReadNanos) return;
        nextReadNanos = now + (long) (READ_PERIOD_SEC * 1e9);
        double v = sensor.getVoltage();
        if (v > 6) volts += (v - volts) * 0.3;    // simple low-pass filter
    }

    public double volts() { return volts; }

    /** Multiply feedforward by this: > 1 on a low battery, < 1 on a fresh one. Kept in a safe range. */
    public double compensation() {
        return Math.max(0.85, Math.min(1.25, NOMINAL_VOLTAGE / volts));
    }

    public boolean found() { return sensor != null; }
}

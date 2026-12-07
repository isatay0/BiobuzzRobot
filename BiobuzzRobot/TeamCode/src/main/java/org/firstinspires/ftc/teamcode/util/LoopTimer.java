package org.firstinspires.ftc.teamcode.util;

/**
 * Measures how long each loop takes. Shown in telemetry as "Loop".
 *   < 15 ms  great
 *   15-30 ms ok
 *   > 40 ms  the drive feels laggy and every PID reacts late -> find what is slow
 *            (usually: no bulk reads, too much telemetry, a Thread.sleep, or a camera).
 */
public class LoopTimer {
    private long last = 0;
    private double loopMs = 0, averageMs = 0, worstMs = 0;

    /** Call once per loop. */
    public void tick() {
        long now = System.nanoTime();
        if (last != 0) {
            loopMs = (now - last) / 1e6;
            averageMs = averageMs == 0 ? loopMs : averageMs * 0.95 + loopMs * 0.05;
            worstMs = Math.max(worstMs * 0.999, loopMs);   // slowly forgets old spikes
        }
        last = now;
    }

    public double ms() { return loopMs; }
    public double averageMs() { return averageMs; }
    public double worstMs() { return worstMs; }
    public double hz() { return averageMs > 0 ? 1000.0 / averageMs : 0; }
}

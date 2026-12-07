package org.firstinspires.ftc.teamcode.control;

import com.bylazar.configurables.annotations.Configurable;

/**
 * ============================================================================================
 *  HEADING CONTROLLER  - turns the whole robot to face a field heading.
 * ============================================================================================
 *
 * Used for:
 *   - AUTO-AIM: our shooter is fixed to the robot, so to aim we turn the whole robot to face the
 *     target cell (TeleOp L1 shot, aim-assist, every Auto shot).
 *   - HEADING HOLD: when the driver is driving straight and not turning, we lock the heading so
 *     the robot doesn't slowly drift/curve (bumps, uneven wheels, a heavier side...).
 *
 * It is a PID controller (see PIDFController) with three angle-specific details:
 *
 *   1. WRAP-AROUND. Headings jump from +180 to -180 degrees. If we want 179 deg and we are at -179,
 *      the real error is 2 deg (turn left a tiny bit), NOT 358 deg (spin all the way around).
 *      wrapDegrees() always gives the shortest way.
 *
 *   2. D FROM THE GYRO. Instead of differentiating the angle, D uses the turn rate measured by the
 *      Pinpoint (deg/s). Cleaner, and no spike when the target heading changes.
 *
 *   3. kS (static friction). A mecanum robot does not move at all below ~0.08-0.15 turn power.
 *      Pure P near the target gives "0.03 power" which does nothing -> the robot stops 3 deg short.
 *      kS adds a minimum push in the right direction. It shrinks a bit over the last KS_FADE_DEG
 *      (to KS_MIN_FRACTION) so it can't rock the robot back and forth at the target.
 *
 *   turn = kP * error + kI * integral - kD * turnRate + kS * sign(error) * fade
 *   (+ turn = counter-clockwise, the Pedro convention.)
 *
 * Tune with: "TUNE: Heading PID" (opmodes/tuning/HeadingTuner) + Panels. Values below are a safe
 * starting point (the other team's tuned values for a similar 4-motor mecanum robot).
 */
@Configurable
public class HeadingController {
    public static double KP = 0.025;          // power per degree of error
    public static double KI = 0.0;            // usually 0 for turning
    public static double KD = 0.0025;         // power per (deg/s) of turn rate
    public static double KS = 0.10;           // minimum turn power (friction)
    public static double MAX_TURN = 0.8;      // never turn harder than this
    public static double KS_FADE_DEG = 6;     // kS shrinks over the last 6 degrees...
    public static double KS_MIN_FRACTION = 0.6; // ...but never below 60% of KS (or it stops short)
    public static double TOLERANCE_DEG = 1.5; // "close enough" for aiming
    public static double SETTLED_RATE_DEG = 15; // deg/s: slower than this = "not turning anymore"
    public static double SETTLE_SEC = 0.12;   // must stay inside tolerance this long -> atTarget()
    public static double I_ZONE_DEG = 8;      // integral only builds up this close

    private final PIDFController pid = new PIDFController(KP, KI, KD);
    private boolean inside = false;
    private long insideSinceNanos = 0;
    private long lastNanos = 0;
    private double lastErrorDeg = 0, lastOutput = 0;

    /**
     * @param headingRad      where the robot faces now (radians, from odometry)
     * @param targetRad       where we want it to face (radians)
     * @param turnRateRadPerS how fast it is turning now (rad/s, from odometry; + = CCW)
     * @return turn power for Pedro DrivePowers (+ = counter-clockwise), clipped to +-MAX_TURN
     */
    public double calculate(double headingRad, double targetRad, double turnRateRadPerS) {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min((now - lastNanos) / 1e9, 0.1);
        lastNanos = now;

        double errorDeg = wrapDegrees(Math.toDegrees(targetRad - headingRad));
        double rateDeg = Math.toDegrees(turnRateRadPerS);
        lastErrorDeg = errorDeg;

        // ---- "Settled" detection: inside tolerance AND not still spinning, for SETTLE_SEC ----
        boolean closeNow = Math.abs(errorDeg) < TOLERANCE_DEG && Math.abs(rateDeg) < SETTLED_RATE_DEG;
        if (closeNow && !inside) insideSinceNanos = now;
        inside = closeNow;

        // ---- PID (gains re-read every loop, so Panels edits apply instantly) ----
        pid.setGains(KP, KI, KD, 0)
                .setIntegralLimits(I_ZONE_DEG, 0.2)
                .setOutputLimits(-MAX_TURN, MAX_TURN);
        // For a fixed target, d(error)/dt = -turnRate.
        double turn = pid.calculateFromError(errorDeg, -rateDeg, dt, 0);

        // Inside the tolerance: stop pushing (prevents buzzing / hunting around the target).
        if (Math.abs(errorDeg) < TOLERANCE_DEG) {
            lastOutput = 0;
            return 0;
        }

        // ---- kS with a partial fade near the target ----
        // Far away: full KS. Close to the target it shrinks to KS_MIN_FRACTION * KS: enough to
        // still beat friction (so it doesn't stop 2 deg short) but gentle enough not to rock.
        double closeness = KS_FADE_DEG <= TOLERANCE_DEG ? 1
                : PIDFController.clip((Math.abs(errorDeg) - TOLERANCE_DEG) / (KS_FADE_DEG - TOLERANCE_DEG), 0, 1);
        double fade = KS_MIN_FRACTION + (1 - KS_MIN_FRACTION) * closeness;
        turn += Math.signum(errorDeg) * KS * fade;

        lastOutput = PIDFController.clip(turn, -MAX_TURN, MAX_TURN);
        return lastOutput;
    }

    /** true once the robot has been pointing at the target (and stopped turning) for SETTLE_SEC. */
    public boolean atTarget() {
        return inside && (System.nanoTime() - insideSinceNanos) / 1e9 >= SETTLE_SEC;
    }

    /** Last error in degrees. + = the target is counter-clockwise (to the left) of the robot. */
    public double errorDeg() { return lastErrorDeg; }

    public double lastOutput() { return lastOutput; }

    public void reset() {
        pid.reset();
        inside = false;
        lastNanos = 0;
        lastOutput = 0;
    }

    /** Any angle in degrees -> the same angle in (-180, 180]. */
    public static double wrapDegrees(double deg) {
        double wrapped = deg % 360.0;
        if (wrapped > 180) wrapped -= 360;
        if (wrapped <= -180) wrapped += 360;
        return wrapped;
    }

    /** Any angle in radians -> the same angle in (-PI, PI]. */
    public static double wrapRadians(double rad) {
        return Math.toRadians(wrapDegrees(Math.toDegrees(rad)));
    }
}

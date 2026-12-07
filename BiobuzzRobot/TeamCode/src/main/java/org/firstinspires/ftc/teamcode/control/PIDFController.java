package org.firstinspires.ftc.teamcode.control;

/**
 * ============================================================================================
 *  PIDF CONTROLLER  - the most important class in this project. Read docs/02_PID_AND_PIDF.md.
 * ============================================================================================
 *
 * A controller answers ONE question, 50-200 times per second:
 *     "I WANT the mechanism at <setpoint>, it IS at <measurement>. What power do I send?"
 *
 *     error  = setpoint - measurement
 *
 *     P term = kP * error                   "the farther away, the harder I push"
 *     I term = kI * (sum of error * dt)     "I've been a little short for a while -> push a bit more"
 *     D term = kD * (how fast error changes) "I'm approaching fast -> brake so I don't overshoot"
 *     F term = kF * setpoint + kS * sign     "I already KNOW roughly what power this needs"
 *                                            (feedforward: no error needed. For a flywheel,
 *                                             power needed is ~proportional to the speed wanted.)
 *
 *     output = P + I + D + F, clipped to [minOutput, maxOutput]
 *
 * Where we use it:
 *   - Flywheel velocity (PIDF: F does ~95% of the work, P fixes the rest)   -> subsystems/Flywheel
 *   - Turning the robot to aim / hold heading (PID + kS)                     -> control/HeadingController
 *   - Driving a distance in the backup auto (PID)                            -> opmodes/auto/BackupAuto
 *   - Pedro's Foresight does its own control for path following.
 *
 * Extras every good FTC PID has (each one explained where it is used below):
 *   - integral zone + anti-windup  (stops I from growing huge while far away)
 *   - derivative on MEASUREMENT    (no "derivative kick" when the setpoint jumps)
 *   - derivative low-pass filter   (encoder noise makes raw D jumpy)
 *   - feedforward scale            (battery-voltage compensation of the F term)
 *   - P/I/D/F terms are kept, so tuning OpModes can graph each one separately.
 *
 * Usage:
 *     PIDFController pid = new PIDFController(0.002, 0, 0, 0.00038);
 *     // every loop:
 *     pid.setGains(KP, KI, KD, KF);              // optional: lets Panels change gains live
 *     double power = pid.calculate(target, measured);
 */
public class PIDFController {

    // ---- Gains ----
    private double kP, kI, kD, kF, kS;

    // ---- Options ----
    private double minOutput = -1, maxOutput = 1;
    private double integralZone = Double.POSITIVE_INFINITY; // only integrate when |error| < this
    private double maxIntegralOutput = 1;                    // |I term| never bigger than this
    private double derivativeSmoothing = 0;                  // 0 = raw D, 0.9 = very smooth (slow) D
    private double tolerance = 0;                            // atSetpoint() band
    private double feedforwardScale = 1;                     // multiplies F (battery compensation)

    // ---- State (remembered between loops) ----
    private double integralSum = 0;
    private double lastMeasurement = 0;
    private double filteredDerivative = 0;
    private boolean firstRun = true;
    private long lastNanos = 0;

    // ---- Last loop's values (for telemetry / graphs) ----
    private double lastError, lastP, lastI, lastD, lastF, lastOutput;

    public PIDFController(double kP, double kI, double kD, double kF) {
        setGains(kP, kI, kD, kF);
    }

    public PIDFController(double kP, double kI, double kD) {
        this(kP, kI, kD, 0);
    }

    // ===================================================================== configuration ====

    public PIDFController setGains(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        return this;
    }

    /** Static feedforward: a constant push (in the setpoint's direction) to beat friction. */
    public PIDFController setKS(double kS) {
        this.kS = kS;
        return this;
    }

    public PIDFController setOutputLimits(double min, double max) {
        minOutput = min;
        maxOutput = max;
        return this;
    }

    /**
     * Anti-windup. The I term only grows while |error| < zone, and |kI * sum| is capped at
     * maxOutput. Without this, during a long spin-up the integral grows huge and the mechanism
     * overshoots massively once it arrives ("integral windup").
     */
    public PIDFController setIntegralLimits(double zone, double maxOutput) {
        integralZone = zone;
        maxIntegralOutput = Math.abs(maxOutput);
        return this;
    }

    /** 0 = no smoothing. 0.5-0.8 is typical for noisy encoder velocities. Must be in [0, 1). */
    public PIDFController setDerivativeSmoothing(double alpha) {
        derivativeSmoothing = Math.max(0, Math.min(0.99, alpha));
        return this;
    }

    public PIDFController setTolerance(double tolerance) {
        this.tolerance = Math.abs(tolerance);
        return this;
    }

    /** Multiplies the F/kS terms. Flywheel: NOMINAL_VOLTAGE / batteryVoltage. */
    public PIDFController setFeedforwardScale(double scale) {
        feedforwardScale = scale;
        return this;
    }

    // ======================================================================= calculation ====

    /** Main method: measures dt itself. Call exactly once per loop. */
    public double calculate(double setpoint, double measurement) {
        long now = System.nanoTime();
        double dt = firstRun ? 0 : (now - lastNanos) / 1e9;
        lastNanos = now;
        return calculate(setpoint, measurement, dt);
    }

    /** Same, with a known dt in seconds (used by the unit tests and simulations). */
    public double calculate(double setpoint, double measurement, double dt) {
        // Derivative on MEASUREMENT: d(error)/dt = d(setpoint)/dt - d(measurement)/dt.
        // When the setpoint is constant, both are the same. When the setpoint JUMPS (new target),
        // d(error)/dt would be a huge spike ("derivative kick"), d(measurement)/dt is not.
        double measurementRate = (firstRun || dt <= 0) ? 0 : (measurement - lastMeasurement) / dt;
        lastMeasurement = measurement;
        return calculateFromError(setpoint - measurement, -measurementRate, dt, setpoint);
    }

    /**
     * Core math when you already know the error AND how fast it is changing.
     * HeadingController uses this: the error is an angle (needs wrap-around) and the rate comes
     * straight from the odometry gyro (cleaner than differentiating the angle ourselves).
     *
     * @param error      setpoint - measurement
     * @param errorRate  d(error)/dt. For a fixed setpoint this is -(measurement speed).
     * @param dt         seconds since the last call (0 on the first call)
     * @param setpoint   only used by the feedforward terms (kF * setpoint, kS * sign(setpoint))
     */
    public double calculateFromError(double error, double errorRate, double dt, double setpoint) {
        // ---- P ----
        double p = kP * error;

        // ---- I (with integral zone + anti-windup) ----
        if (Math.abs(error) > integralZone) {
            integralSum = 0;                 // far away: P does the work, forget the past
        } else if (dt > 0 && dt < 0.5) {     // ignore crazy dt (OpMode paused / first loop)
            integralSum += error * dt;
        }
        if (kI != 0) {                       // cap the I term so it can never dominate
            double maxSum = maxIntegralOutput / Math.abs(kI);
            integralSum = clip(integralSum, -maxSum, maxSum);
        }
        double i = kI * integralSum;

        // ---- D (low-pass filtered) ----
        filteredDerivative = derivativeSmoothing * filteredDerivative + (1 - derivativeSmoothing) * errorRate;
        double d = kD * filteredDerivative;

        // ---- F (feedforward) ----
        double f = (kF * setpoint + kS * Math.signum(setpoint)) * feedforwardScale;

        double output = clip(p + i + d + f, minOutput, maxOutput);

        firstRun = false;
        lastError = error;
        lastP = p;
        lastI = i;
        lastD = d;
        lastF = f;
        lastOutput = output;
        return output;
    }

    /** Forget the past (integral, derivative history). Call when the mechanism is re-enabled. */
    public void reset() {
        integralSum = 0;
        filteredDerivative = 0;
        firstRun = true;
        lastError = lastP = lastI = lastD = lastF = lastOutput = 0;
    }

    public boolean atSetpoint() {
        return !firstRun && Math.abs(lastError) <= tolerance;
    }

    // ---- getters for telemetry / Panels graphs ----
    public double getError() { return lastError; }
    public double getP() { return lastP; }
    public double getI() { return lastI; }
    public double getD() { return lastD; }
    public double getF() { return lastF; }
    public double getOutput() { return lastOutput; }

    static double clip(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}

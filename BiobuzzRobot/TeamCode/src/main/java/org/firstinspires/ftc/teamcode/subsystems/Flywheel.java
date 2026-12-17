package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.PIDFController;
import org.firstinspires.ftc.teamcode.util.Battery;
import org.firstinspires.ftc.teamcode.util.Graphs;

/**
 * ============================================================================================
 *  FLYWHEEL - held at an exact speed with our own PIDF. ONE motor for now (the second broke);
 *  set RobotConfig.USE_SHOOTER_RIGHT = true when it is replaced.
 * ============================================================================================
 *
 * Why speed control matters: the ball leaves at (roughly) the wheel's surface speed. A flywheel
 * that is 100 ticks/s slow shoots short. After every ball the wheel slows down (the ball steals
 * energy), and the controller must push it back up FAST, before the next ball.
 *
 * Why our own PIDF instead of the motor's built-in RUN_USING_ENCODER:
 *   - the built-in one runs at a fixed 20 Hz and can't be tuned live in Panels;
 *   - ours has battery-voltage compensation on the feedforward;
 *   - ours has a "boost" (full power when far below target) for fast spin-up and recovery;
 *   - ours handles 2 encoders on one shaft and keeps working if one encoder cable falls out.
 *
 *   power = KV * target * (12 V / battery)   <- feedforward (F): does ~95% of the work
 *         + KS * (12 V / battery)            <- friction feedforward
 *         + KP * error + KI * sum + KD * rate <- feedback (PID): fixes what F gets wrong
 *
 * Units: ticks per second (what DcMotorEx.getVelocity() returns). A goBILDA 6000 rpm motor has 28
 * ticks per motor revolution: 1000 ticks/s = 2143 rpm.
 *
 * TUNE: "TUNE: Flywheel PIDF" + Panels Graph. Procedure: docs/02_PID_AND_PIDF.md section 5.
 */
@Configurable
public class Flywheel implements Subsystem {

    // ---- Feedforward ----
    // KV ~ 1 / (top speed in ticks/s at 12 V). Our old simulator: ~219 ticks/s per volt -> 2628 at 12 V
    // -> KV ~ 1/2628 = 0.00038. The tuner measures the real top speed for you.
    public static double KV = 0.00038;
    public static double KS = 0.0;

    // ---- Feedback ----
    public static double KP = 0.002;     // 100 ticks/s too slow -> +0.2 power
    public static double KI = 0.0;       // usually 0; tiny value only if it always settles low
    public static double KD = 0.0;       // usually 0 for flywheels (velocity is already noisy)
    public static double I_ZONE = 150;   // only integrate within 150 ticks/s of target

    // ---- Boost: full power while far below target (bang-bang). Faster spin-up + recovery. ----
    public static boolean USE_BOOST = true;
    public static double BOOST_BELOW = 250;

    // ---- "At speed" = within tolerance for a short time (not just touching it once). ----
    public static double AT_SPEED_TOLERANCE = 50;
    public static double AT_SPEED_SETTLE_SEC = 0.08;

    // ---- Limits ----
    // goBILDA 6000 rpm motor: 6000 / 60 * 28 = 2800 ticks/s with no load. maxReachable() lowers
    // this further on a weak battery.
    public static double MAX_TARGET = 2800;
    // Full power reaches about this many ticks/s per battery volt (measure with the tuner).
    public static double FULL_POWER_TPS_PER_VOLT = 219;
    // Keep this much speed in reserve so the controller can still recover after a shot.
    public static double SPEED_RESERVE = 150;

    // ---- Encoder health: if one encoder reads much less than the other, trust the higher one. ----
    public static double ENCODER_FAULT_RATIO = 0.5;
    public static double ENCODER_FAULT_MIN_TPS = 400;

    // ---- Safety: motors fighting each other (one direction wrong in RobotConfig). ----
    // Both get positive power but one encoder turns backwards -> cut power so nothing burns out.
    public static double FIGHT_MIN_TPS = 150;
    public static double FIGHT_SEC = 0.3;

    public static final double TICKS_PER_REV = 28;

    private final DcMotorEx left, right;
    private final Battery battery;
    private final PIDFController pid = new PIDFController(KP, KI, KD, KV);

    private double target = 0;
    private double velocity = 0, leftVel = 0, rightVel = 0, power = 0;
    private double openLoopPower = Double.NaN;  // tuner only: fixed power, no PID
    private boolean boosting = false;
    private String encoderWarning = null;
    private long withinToleranceSince = -1;
    private long fightingSince = -1;
    private boolean fightFault = false;   // latched until the target goes back to 0

    public Flywheel(HardwareMap hw, Battery battery) {
        this.battery = battery;
        left = setUp(hw, RobotConfig.SHOOTER_LEFT, RobotConfig.SHOOTER_LEFT_DIR);
        right = RobotConfig.USE_SHOOTER_RIGHT ? setUp(hw, RobotConfig.SHOOTER_RIGHT, RobotConfig.SHOOTER_RIGHT_DIR) : null;
    }

    private static DcMotorEx setUp(HardwareMap hw, String name, DcMotor.Direction dir) {
        DcMotorEx m = hw.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(dir);
        // RUN_WITHOUT_ENCODER = "setPower is raw power". The encoder still counts and
        // getVelocity() still works; WE do the speed control.
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // FLOAT: when we stop, let the heavy wheel coast down instead of slamming the gearbox.
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setPower(0);
        return m;
    }

    // ========================================================================= commands =====

    /** Spin to this speed (ticks/s). 0 = stop. */
    public void setTarget(double ticksPerSecond) {
        double t = Math.max(0, Math.min(MAX_TARGET, ticksPerSecond));
        if (t == 0 && target != 0) pid.reset();
        target = t;
    }

    /** TUNER ONLY: raw power, no PID (to measure top speed). Double.NaN = back to normal. */
    public void setOpenLoopPower(double p) { openLoopPower = p; }

    // ========================================================================= update =======

    @Override
    public void update() {
        if (!available()) return;

        readVelocity();

        if (!Double.isNaN(openLoopPower)) {
            power = openLoopPower;
            boosting = false;
        } else if (target <= 0) {
            power = 0;
            boosting = false;
            fightFault = false;               // re-spinning clears the fault (re-checked at once)
            pid.reset();
        } else if (fightFault) {
            power = 0;
            boosting = false;
        } else {
            // Re-read gains every loop so Panels changes apply instantly.
            pid.setGains(KP, KI, KD, KV)
                    .setKS(KS)
                    .setIntegralLimits(I_ZONE, 0.3)
                    .setOutputLimits(0, 1)                    // a flywheel never needs reverse power
                    .setFeedforwardScale(battery.compensation());
            double pidPower = pid.calculate(target, velocity);
            boosting = USE_BOOST && target - velocity > BOOST_BELOW;
            power = boosting ? 1.0 : pidPower;
        }

        checkFighting();
        if (fightFault) power = 0;

        if (left != null) left.setPower(power);
        if (right != null) right.setPower(power);

        // ---- at-speed tracking ----
        long now = System.nanoTime();
        if (target > 0 && Math.abs(target - velocity) <= AT_SPEED_TOLERANCE) {
            if (withinToleranceSince < 0) withinToleranceSince = now;
        } else {
            withinToleranceSince = -1;
        }

        Graphs.add("Flywheel target", target);
        Graphs.add("Flywheel actual", velocity);
        Graphs.add("Flywheel power", power);
    }

    /** Both motors powered forward, but their encoders turn in OPPOSITE directions = they fight. */
    private void checkFighting() {
        long now = System.nanoTime();
        boolean fighting = left != null && right != null && power > 0.2
                && Math.min(leftVel, rightVel) < -FIGHT_MIN_TPS && Math.max(leftVel, rightVel) > FIGHT_MIN_TPS;
        if (!fighting) {
            fightingSince = -1;
        } else if (fightingSince < 0) {
            fightingSince = now;
        } else if ((now - fightingSince) / 1e9 >= FIGHT_SEC) {
            fightFault = true;
        }
    }

    private void readVelocity() {
        leftVel = left != null ? left.getVelocity() : Double.NaN;
        rightVel = right != null ? right.getVelocity() : Double.NaN;
        encoderWarning = null;
        if (left == null || right == null) {
            velocity = left != null ? leftVel : rightVel;
            if (RobotConfig.USE_SHOOTER_RIGHT) encoderWarning = "only ONE flywheel motor found in the configuration";
            return;
        }
        double hi = Math.max(leftVel, rightVel), lo = Math.min(leftVel, rightVel);
        if (hi > ENCODER_FAULT_MIN_TPS && lo < hi * ENCODER_FAULT_RATIO) {
            // One encoder reads much less than the other: unplugged cable or wrong port. Both
            // motors share a shaft, so the faster reading is the true one.
            velocity = hi;
            encoderWarning = String.format(java.util.Locale.US, "encoders disagree (L %.0f / R %.0f): check cables", leftVel, rightVel);
        } else {
            velocity = (leftVel + rightVel) / 2;
        }
    }

    @Override
    public void stop() {
        target = 0;
        openLoopPower = Double.NaN;
        fightFault = false;
        power = 0;
        pid.reset();
        if (left != null) left.setPower(0);
        if (right != null) right.setPower(0);
    }

    // ========================================================================= queries ======

    public boolean available() { return left != null || right != null; }

    public double target() { return target; }

    public double velocity() { return velocity; }

    public double leftVelocity() { return leftVel; }

    public double rightVelocity() { return rightVel; }

    public double power() { return power; }

    public boolean boosting() { return boosting; }

    public double rpm() { return velocity / TICKS_PER_REV * 60; }

    public String encoderWarning() {
        return fightFault ? "STOPPED: motors fight each other, flip ONE direction in RobotConfig" : encoderWarning;
    }

    public boolean fightFault() { return fightFault; }

    public PIDFController pid() { return pid; }

    /** true once the speed has stayed within AT_SPEED_TOLERANCE for AT_SPEED_SETTLE_SEC. */
    public boolean atSpeed() {
        return target > 0 && withinToleranceSince >= 0
                && (System.nanoTime() - withinToleranceSince) / 1e9 >= AT_SPEED_SETTLE_SEC;
    }

    /** Fastest speed we can reliably hold on the current battery. */
    public double maxReachable() {
        return Math.min(MAX_TARGET, FULL_POWER_TPS_PER_VOLT * battery.volts() - SPEED_RESERVE);
    }

    @Override
    public void addTelemetry(Telemetry t) {
        if (!available()) {
            t.addLine("Flywheel: NOT CONFIGURED (" + RobotConfig.SHOOTER_LEFT + ")");
            return;
        }
        t.addData("Flywheel", "%.0f / %.0f t/s (%.0f rpm)  pwr %.2f%s%s", velocity, target, rpm(), power,
                boosting ? " BOOST" : "", atSpeed() ? "  AT SPEED" : "");
        if (left != null && right != null) t.addData("Flywheel L / R", "%.0f / %.0f t/s", leftVel, rightVel);
        if (fightFault) t.addData("!! Flywheel", "STOPPED: the two motors fight each other. Flip ONE direction in config/RobotConfig.java");
        if (encoderWarning != null) t.addData("!! Flywheel", encoderWarning);
    }
}

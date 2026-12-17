package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Graphs;

import java.util.Locale;

/**
 * ============================================================================================
 *  SHOOTER - a STATE MACHINE that coordinates Flywheel + Gate + Intake.  docs/04_STATE_MACHINES.md
 * ============================================================================================
 *
 * A volley (shooting all balls) is a sequence of steps, each waiting for something:
 *
 *   IDLE --requestShot()--> SPIN_UP --flywheel at speed AND robot aimed--> OPEN_GATE
 *     ^                      (or SPINUP_TIMEOUT)                              | gate swung open
 *     |                                                                       v
 *     |                     RECOVER <----a ball went through (speed dip)---- FEED
 *     |                       | speed back within tolerance --------------->  |
 *     |                                                                       | all balls shot,
 *     +------------------------ CLEAR (push leftovers, close gate) <----------+ or nothing came
 *
 * One ball at a time: the intake pushes ONE ball, we SEE it hit the flywheel (the speed dips by
 * SHOT_DIP), stop the intake, wait for the flywheel to recover, then feed the next. Every ball
 * leaves at the right speed. (Feeding all 4 at once = balls 2-4 leave slow and fall short.)
 *
 * Why a state machine and not  sleep(500)?  loop() must return in ~10 ms so the drive, odometry
 * and PIDs keep running. A state machine remembers WHERE it is in the sequence between loops,
 * so it never blocks. You can drive, aim and shoot at the same time.
 *
 * How OpModes use it (every loop):
 *     shooter.setDriverIntake(power);     // used while IDLE
 *     shooter.setSpinUp(r2Held);          // pre-spin while IDLE
 *     if (l1Pressed) shooter.requestShot();
 *     shooter.setAimReady(heading.atTarget());
 *     shooter.update();                   // Robot.write() calls this
 */
@Configurable
public class Shooter implements Subsystem {

    public static int BALLS_PER_VOLLEY = 4;          // 4 preloaded pollen per robot in BIOBUZZ
    public static boolean ONE_BALL_AT_A_TIME = true; // false = old behaviour: feed continuously
    public static double SPINUP_TIMEOUT_SEC = 2.0;   // max wait for speed + aim
    public static boolean FIRE_ON_TIMEOUT = true;    // after the timeout: shoot anyway (Auto: yes)
    public static double SHOT_DIP = 80;              // ticks/s drop from peak = "a ball went through"
    public static double NO_BALL_TIMEOUT_SEC = 0.8;  // feeding this long with no dip = robot is empty
    public static double RECOVER_TOLERANCE = 60;     // feed the next ball once this close to target
    public static double RECOVER_MIN_SEC = 0.03;
    public static double RECOVER_MAX_SEC = 0.5;      // safety: feed anyway after this
    public static double CLEAR_SEC = 0.25;           // intake keeps running after the last ball
    public static double CONTINUOUS_FEED_SEC = 2.0;  // only when ONE_BALL_AT_A_TIME = false
    public static double IDLE_VELOCITY = 0;          // >0 keeps the wheel turning between volleys

    public enum State { IDLE, SPIN_UP, OPEN_GATE, FEED, RECOVER, CLEAR }

    private final Flywheel flywheel;
    private final Gate gate;
    private final Intake intake;
    private final Targeting targeting;

    private State state = State.IDLE;
    private long stateStartNanos = System.nanoTime();

    // ---- inputs (set by the OpMode every loop) ----
    private double driverIntake = 0;
    private boolean spinUpRequested = false;
    private boolean manualFire = false;
    private boolean gateHeld = false;
    private boolean aimReady = false;
    private double speedOverride = Double.NaN;

    // ---- volley bookkeeping ----
    private double lockedSpeed = 0;   // speed is frozen once feeding starts (bumps don't change it)
    private double peakVelocity = 0;
    private boolean dipArmed = true;
    private int ballsShot = 0, ballsWanted = BALLS_PER_VOLLEY;
    private int volleysFinished = 0;
    private String lastResult = "";
    private boolean tooFar = false;

    public Shooter(Flywheel flywheel, Gate gate, Intake intake, Targeting targeting) {
        this.flywheel = flywheel;
        this.gate = gate;
        this.intake = intake;
        this.targeting = targeting;
    }

    // ========================================================================= commands =====

    /** Start a volley of BALLS_PER_VOLLEY balls (ignored if one is already running). */
    public void requestShot() { requestShot(BALLS_PER_VOLLEY); }

    public void requestShot(int balls) {
        if (state != State.IDLE || !flywheel.available()) return;
        ballsWanted = Math.max(1, balls);
        ballsShot = 0;
        aimReady = false;
        setState(State.SPIN_UP);
    }

    /** Stop the volley right now (driver changed their mind, or Auto ran out of time). */
    public void cancel() {
        if (state != State.IDLE) lastResult = "cancelled after " + ballsShot;
        setState(State.IDLE);
    }

    /** Report every loop while busy: true when the robot points at the target. */
    public void setAimReady(boolean ready) { aimReady = ready; }

    /** Intake power from the driver (used only while IDLE). + = in. */
    public void setDriverIntake(double power) { driverIntake = power; }

    /** Pre-spin the flywheel to the LUT speed while IDLE (saves time before a shot). */
    public void setSpinUp(boolean spin) { spinUpRequested = spin; }

    /** Hold to fire immediately: gate open + feed, no speed/aim checks (driver override). */
    public void setManualFire(boolean fire) { manualFire = fire; }

    /**
     * TeleOp X / Cross held: gate OPEN and the flywheel spins to the speed for this distance, but
     * the intake stays under the driver's control (R2 pushes the balls in). Used only while IDLE.
     */
    public void setGateHeld(boolean held) { gateHeld = held; }

    /** Tuners: use this speed instead of the LUT. NaN = use the LUT. */
    public void setSpeedOverride(double ticksPerSecond) { speedOverride = ticksPerSecond; }

    // ========================================================================= update =======

    @Override
    public void update() {
        // The speed we would want right now (LUT for the current distance, or the override).
        double wanted = Double.isNaN(speedOverride) ? targeting.lutSpeed() : speedOverride;
        double reachable = flywheel.maxReachable();
        tooFar = wanted > reachable;
        double liveSpeed = Math.round(Math.min(wanted, reachable) / 10.0) * 10.0; // 10 t/s steps: no jitter

        double t = secondsInState();
        double vel = flywheel.velocity();
        double flyTarget, intakePower;
        boolean gateOpen;

        switch (state) {
            case IDLE:
            default:
                gateOpen = manualFire || gateHeld;
                intakePower = manualFire ? Intake.FEED_POWER : driverIntake;
                flyTarget = (spinUpRequested || manualFire || gateHeld) ? liveSpeed : IDLE_VELOCITY;
                break;

            case SPIN_UP:                              // wheel speeding up + robot turning to aim
                gateOpen = false;
                intakePower = 0;
                flyTarget = liveSpeed;
                boolean ready = flywheel.atSpeed() && aimReady;
                if (ready || (FIRE_ON_TIMEOUT && t > SPINUP_TIMEOUT_SEC)) {
                    if (!ready) lastResult = "fired on timeout (speed or aim not ready)";
                    lockedSpeed = liveSpeed;
                    setState(State.OPEN_GATE);
                }
                break;

            case OPEN_GATE:                            // give the servo time to swing open
                gateOpen = true;
                intakePower = 0;
                flyTarget = lockedSpeed;
                if (gate.isFullyOpen() || !gate.available()) startFeeding(vel);
                break;

            case FEED:                                 // push balls until we see one go through
                gateOpen = true;
                intakePower = Intake.FEED_POWER;
                flyTarget = lockedSpeed;
                peakVelocity = Math.max(peakVelocity, vel);
                boolean ballWentThrough = dipArmed && peakVelocity - vel > SHOT_DIP;
                if (ballWentThrough) {
                    ballsShot++;
                    dipArmed = false;
                }
                if (ONE_BALL_AT_A_TIME) {
                    if (ballsShot >= ballsWanted) {
                        lastResult = "shot " + ballsShot;
                        setState(State.CLEAR);
                    } else if (ballWentThrough) {
                        intakePower = 0;               // stop NOW, before the next ball rolls in
                        setState(State.RECOVER);
                    } else if (t > NO_BALL_TIMEOUT_SEC) {
                        lastResult = "empty after " + ballsShot;
                        setState(State.CLEAR);
                    }
                } else {
                    // Continuous: keep feeding; re-arm the dip counter when the speed comes back.
                    if (!dipArmed && Math.abs(lockedSpeed - vel) < RECOVER_TOLERANCE) {
                        dipArmed = true;
                        peakVelocity = vel;
                    }
                    if (t > CONTINUOUS_FEED_SEC) {
                        lastResult = "fed " + CONTINUOUS_FEED_SEC + " s, saw " + ballsShot;
                        setState(State.CLEAR);
                    }
                }
                break;

            case RECOVER:                              // wait for the wheel to get its speed back
                gateOpen = true;
                intakePower = 0;
                flyTarget = lockedSpeed;
                boolean recovered = Math.abs(lockedSpeed - vel) < RECOVER_TOLERANCE && t > RECOVER_MIN_SEC;
                if (recovered || t > RECOVER_MAX_SEC) startFeeding(vel);
                break;

            case CLEAR:                                // push out anything left, then close
                gateOpen = true;
                intakePower = Intake.FEED_POWER;
                flyTarget = lockedSpeed;
                if (t > CLEAR_SEC) {
                    volleysFinished++;
                    setState(State.IDLE);
                    gateOpen = false;
                    intakePower = 0;
                }
                break;
        }

        // ---- write the decisions to the mechanisms ----
        flywheel.setTarget(flyTarget);
        gate.set(gateOpen);
        intake.setPower(intakePower);
        flywheel.update();
        gate.update();
        intake.update();

        Graphs.add("Shooter state", state.ordinal());
        Graphs.add("Balls shot", ballsShot);
    }

    private void startFeeding(double vel) {
        peakVelocity = vel;
        dipArmed = true;
        setState(State.FEED);
    }

    private void setState(State s) {
        state = s;
        stateStartNanos = System.nanoTime();
    }

    private double secondsInState() { return (System.nanoTime() - stateStartNanos) / 1e9; }

    @Override
    public void stop() {
        setState(State.IDLE);
        driverIntake = 0;
        spinUpRequested = false;
        manualFire = false;
        gateHeld = false;
        flywheel.stop();
        gate.stop();
        intake.stop();
    }

    // ========================================================================= queries ======

    public boolean isBusy() { return state != State.IDLE; }

    public State state() { return state; }

    public int ballsShot() { return ballsShot; }

    /** Increases by 1 each time a volley finishes (Auto uses it to know a shot is complete). */
    public int volleysFinished() { return volleysFinished; }

    public boolean tooFar() { return tooFar; }

    public String lastResult() { return lastResult; }

    @Override
    public void addTelemetry(Telemetry t) {
        String s = state == State.IDLE ? (lastResult.isEmpty() ? "ready" : "ready (last: " + lastResult + ")")
                : String.format(Locale.US, "%s  ball %d/%d", state, Math.min(ballsShot + 1, ballsWanted), ballsWanted);
        t.addData("Shooter", s);
        if (tooFar) t.addData("!! TOO FAR", "battery can't reach that speed: move closer");
    }
}

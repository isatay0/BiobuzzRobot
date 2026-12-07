package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Gamepad helper: "was this button JUST pressed?", "held for 1 second?", "double-tapped?".
 *
 * Why: in loop() a button is "true" for MANY loops while your finger is on it (a loop is ~10 ms).
 * If you write  if (gamepad1.a) count++;  one press adds ~20. You almost always want the EDGE:
 * the single loop where it changed from up to down. This class remembers last loop's state.
 *
 *     GamepadEx pad = new GamepadEx();
 *     // once at the top of every loop:
 *     pad.update(gamepad1);
 *     if (pad.pressed(GamepadEx.Button.A)) toggle = !toggle;   // once per press
 *     if (pad.down(GamepadEx.Button.B)) ...                     // every loop while held
 *     if (pad.heldFor(GamepadEx.Button.DPAD_RIGHT, 1.0)) ...    // once, after holding 1 s
 *
 * PlayStation names: A = Cross, B = Circle, X = Square, Y = Triangle, BACK = Share, START = Options.
 */
public class GamepadEx {

    public enum Button {
        A, B, X, Y,
        DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT,
        LEFT_BUMPER, RIGHT_BUMPER,
        LEFT_STICK_BUTTON, RIGHT_STICK_BUTTON,
        START, BACK,
        LEFT_TRIGGER, RIGHT_TRIGGER   // trigger counted as a button when pressed past TRIGGER_THRESHOLD
    }

    public static double TRIGGER_THRESHOLD = 0.3;
    public static double DOUBLE_TAP_SEC = 0.30;

    private static final int N = Button.values().length;
    private final boolean[] now = new boolean[N];
    private final boolean[] before = new boolean[N];
    private final double[] downSince = new double[N];      // when the current press started
    private final double[] lastPressAt = new double[N];    // when the previous press started
    private final boolean[] holdFired = new boolean[N];
    private final boolean[] doubleTap = new boolean[N];

    private double leftX, leftY, rightX, rightY, leftTrigger, rightTrigger;
    private boolean connected = false;

    public GamepadEx() {
        for (int i = 0; i < N; i++) lastPressAt[i] = -1e9;
    }

    /** Call ONCE per loop, before reading anything. */
    public void update(Gamepad g) {
        double t = System.nanoTime() / 1e9;
        connected = g != null;
        if (g == null) return;
        leftX = g.left_stick_x;
        leftY = g.left_stick_y;
        rightX = g.right_stick_x;
        rightY = g.right_stick_y;
        leftTrigger = g.left_trigger;
        rightTrigger = g.right_trigger;

        for (Button b : Button.values()) {
            int i = b.ordinal();
            before[i] = now[i];
            now[i] = read(g, b);
            doubleTap[i] = false;
            if (now[i] && !before[i]) {                 // just pressed
                doubleTap[i] = t - lastPressAt[i] <= DOUBLE_TAP_SEC;
                lastPressAt[i] = t;
                downSince[i] = t;
                holdFired[i] = false;
            }
        }
    }

    private static boolean read(Gamepad g, Button b) {
        switch (b) {
            case A: return g.a;
            case B: return g.b;
            case X: return g.x;
            case Y: return g.y;
            case DPAD_UP: return g.dpad_up;
            case DPAD_DOWN: return g.dpad_down;
            case DPAD_LEFT: return g.dpad_left;
            case DPAD_RIGHT: return g.dpad_right;
            case LEFT_BUMPER: return g.left_bumper;
            case RIGHT_BUMPER: return g.right_bumper;
            case LEFT_STICK_BUTTON: return g.left_stick_button;
            case RIGHT_STICK_BUTTON: return g.right_stick_button;
            case START: return g.start;
            case BACK: return g.back;
            case LEFT_TRIGGER: return g.left_trigger > TRIGGER_THRESHOLD;
            case RIGHT_TRIGGER: return g.right_trigger > TRIGGER_THRESHOLD;
            default: return false;
        }
    }

    /** true every loop while the button is held down. */
    public boolean down(Button b) { return now[b.ordinal()]; }

    /** true for ONE loop: the moment the button goes down. */
    public boolean pressed(Button b) { return now[b.ordinal()] && !before[b.ordinal()]; }

    /** true for ONE loop: the moment the button is let go. */
    public boolean released(Button b) { return !now[b.ordinal()] && before[b.ordinal()]; }

    /** true for ONE loop: the second press of a quick double press. */
    public boolean doubleTapped(Button b) { return doubleTap[b.ordinal()]; }

    /** true for ONE loop: when the button has been held for 'seconds' (once per hold). */
    public boolean heldFor(Button b, double seconds) {
        int i = b.ordinal();
        if (!now[i] || holdFired[i]) return false;
        if (System.nanoTime() / 1e9 - downSince[i] >= seconds) {
            holdFired[i] = true;
            return true;
        }
        return false;
    }

    /** How long the button has been held (0 if it is up). */
    public double heldSeconds(Button b) {
        int i = b.ordinal();
        return now[i] ? System.nanoTime() / 1e9 - downSince[i] : 0;
    }

    // ---- Sticks: raw values. Remember: stick UP gives NEGATIVE y. ----
    public double leftX() { return leftX; }
    public double leftY() { return leftY; }
    public double rightX() { return rightX; }
    public double rightY() { return rightY; }
    public double leftTrigger() { return leftTrigger; }
    public double rightTrigger() { return rightTrigger; }
    public boolean connected() { return connected; }

    /**
     * Deadband + response curve for driving.
     *   - |value| below 'deadband' -> 0 (sticks never rest at exactly 0).
     *   - then rescaled so just past the deadband is ~0 (no jump).
     *   - 'expo' 0 = linear, 1 = cubic. Higher = finer control at low speed, same top speed.
     */
    public static double shape(double value, double deadband, double expo) {
        double a = Math.abs(value);
        if (a <= deadband) return 0;
        double x = (a - deadband) / (1 - deadband);          // 0..1
        double curved = (1 - expo) * x + expo * x * x * x;   // blend linear and cubic
        return Math.copySign(Math.min(1, curved), value);
    }
}

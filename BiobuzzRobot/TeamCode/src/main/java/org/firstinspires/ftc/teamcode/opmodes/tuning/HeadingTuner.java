package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.FieldConstants;
import org.firstinspires.ftc.teamcode.control.HeadingController;
import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.GamepadEx;
import org.firstinspires.ftc.teamcode.util.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.util.Graphs;

import java.util.Locale;

/**
 * ============================================================================================
 *  TUNE: Heading PID  - turning to aim and heading hold. docs/02_PID_AND_PIDF.md section 6.
 * ============================================================================================
 *
 * Put the robot on the RESET spot (FieldConstants.RESET_*) in INIT. Panels Graph: tick
 * "Heading error" and "Turn power".
 *
 *   A / Cross            turn test: +45, back, +90, back, +180, back (relative to now)
 *   X / Square           face the target cell and hold (press again to stop)
 *   B / Circle           stop
 *   Sticks               drive by hand while nothing runs
 *   D-pad LEFT / RIGHT   choose KP / KI / KD / KS / MAX_TURN
 *   D-pad UP / DOWN      change it
 *   INIT: D-pad LEFT = red, RIGHT = blue
 *
 * Order: KS first (with KP = 0: smallest power that turns the robot at all), then KP until the
 * turns are fast without swinging past, then KD if it overshoots. KI usually stays 0.
 */
@TeleOp(name = "TUNE: Heading PID", group = "Tuning")
public class HeadingTuner extends RobotOpMode {

    private static final String[] NAMES = { "KP", "KI", "KD", "KS", "MAX_TURN" };
    private static final double[] STEPS = { 0.002, 0.001, 0.0005, 0.01, 0.05 };
    private static final double[] TEST = { 45, 0, 90, 0, 180, 0 };   // degrees from the test start
    private static final double STEP_TIMEOUT = 3.0;

    private final HeadingController controller = new HeadingController();
    private Alliance alliance = Alliance.RED;
    private int selected = 0;
    private int testIndex = -1;          // -1 = no test running
    private boolean facingTarget = false;
    private double testZero, stepStart, stepOvershoot;
    private final StringBuilder results = new StringBuilder();

    @Override
    protected void onInit() { }

    @Override
    protected void onInitLoop() {
        if (driver.pressed(Button.DPAD_LEFT)) alliance = Alliance.RED;
        if (driver.pressed(Button.DPAD_RIGHT)) alliance = Alliance.BLUE;
        telemetry.addData("Alliance", alliance + " (D-pad L/R).  Robot on the RESET spot.");
    }

    @Override
    protected void onStart() {
        robot.alliance = alliance;
        robot.drive.setPose(FieldConstants.resetPose(alliance));
    }

    @Override
    protected boolean showRobotTelemetry() { return false; }

    @Override
    protected void onLoop() {
        Pose pose = robot.drive.pose();
        double now = runtime.seconds();
        double omega = robot.drive.velocity().omega;

        if (driver.pressed(Button.A)) {
            testIndex = 0;
            testZero = pose.heading();
            facingTarget = false;
            results.setLength(0);
            startStep(now);
        }
        if (driver.pressed(Button.X)) {
            facingTarget = !facingTarget;
            testIndex = -1;
            controller.reset();
        }
        if (driver.pressed(Button.B)) {
            testIndex = -1;
            facingTarget = false;
        }
        if (driver.pressed(Button.DPAD_RIGHT)) selected = (selected + 1) % NAMES.length;
        if (driver.pressed(Button.DPAD_LEFT)) selected = (selected + NAMES.length - 1) % NAMES.length;
        if (driver.pressed(Button.DPAD_UP)) set(selected, get(selected) + STEPS[selected]);
        if (driver.pressed(Button.DPAD_DOWN)) set(selected, Math.max(0, get(selected) - STEPS[selected]));

        double turn;
        if (testIndex >= 0) {
            double target = testZero + Math.toRadians(TEST[testIndex]);
            turn = controller.calculate(pose.heading(), target, omega);
            // overshoot = how far past the target it went (error changed sign)
            double err = controller.errorDeg();
            double stepSize = TEST[testIndex] - (testIndex == 0 ? 0 : TEST[testIndex - 1]);
            if (Math.signum(err) != 0 && Math.signum(err) != Math.signum(stepSize)) {
                stepOvershoot = Math.max(stepOvershoot, Math.abs(err));
            }
            boolean done = controller.atTarget() || now - stepStart > STEP_TIMEOUT;
            if (done) {
                results.append(String.format(Locale.US, "%+.0f deg: %s, overshoot %.1f deg\n", stepSize,
                        controller.atTarget() ? String.format(Locale.US, "%.2f s", now - stepStart) : "TIMEOUT",
                        stepOvershoot));
                testIndex++;
                if (testIndex >= TEST.length) testIndex = -1;
                else startStep(now);
            }
            robot.drive.drive(0, 0, turn);
        } else if (facingTarget) {
            turn = controller.calculate(pose.heading(), robot.targeting.aimHeading(), omega);
            robot.drive.drive(0, 0, turn);
        } else {
            turn = GamepadEx.shape(-driver.rightX(), 0.05, 0.3) * 0.6;
            robot.drive.drive(GamepadEx.shape(-driver.leftY(), 0.05, 0.3) * 0.6,
                    GamepadEx.shape(-driver.leftX(), 0.05, 0.3) * 0.6, turn);
        }

        Graphs.add("Heading error", controller.errorDeg());
        Graphs.add("Turn power", turn);
        Graphs.add("Turn rate (deg/s)", Math.toDegrees(omega));

        telemetry.addLine(testIndex >= 0 ? "TURN TEST step " + (testIndex + 1) + "/" + TEST.length
                : facingTarget ? "FACING TARGET (X = stop)" : "manual (A = turn test, X = face target)");
        telemetry.addData("Heading", "%.1f deg   error %.1f   power %.2f %s", Math.toDegrees(pose.heading()),
                controller.errorDeg(), turn, controller.atTarget() ? "  ON TARGET" : "");
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addLine((i == selected ? ">> " : "   ") + NAMES[i] + " = " + String.format(Locale.US, "%.4f", get(i)));
        }
        if (results.length() > 0) telemetry.addLine("Results:\n" + results);
        telemetry.addLine(String.format(Locale.US, "Paste into HeadingController.java: KP = %.4f; KI = %.4f; KD = %.4f; KS = %.3f; MAX_TURN = %.2f;",
                HeadingController.KP, HeadingController.KI, HeadingController.KD, HeadingController.KS, HeadingController.MAX_TURN));
    }

    private void startStep(double now) {
        stepStart = now;
        stepOvershoot = 0;
        controller.reset();
    }

    private static double get(int i) {
        switch (i) {
            case 0: return HeadingController.KP;
            case 1: return HeadingController.KI;
            case 2: return HeadingController.KD;
            case 3: return HeadingController.KS;
            default: return HeadingController.MAX_TURN;
        }
    }

    private static void set(int i, double v) {
        switch (i) {
            case 0: HeadingController.KP = v; break;
            case 1: HeadingController.KI = v; break;
            case 2: HeadingController.KD = v; break;
            case 3: HeadingController.KS = v; break;
            default: HeadingController.MAX_TURN = Math.min(1, v); break;
        }
    }
}

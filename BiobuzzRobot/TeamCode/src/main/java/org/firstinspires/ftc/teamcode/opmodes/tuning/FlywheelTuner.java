package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.util.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.util.RobotFiles;

import java.util.Locale;

/**
 * ============================================================================================
 *  TUNE: Flywheel PIDF  - full procedure in docs/02_PID_AND_PIDF.md (section 5).
 * ============================================================================================
 *
 * The robot does NOT drive. Best with Panels open (http://192.168.43.1:8001):
 *   Graph tab: tick "Flywheel target", "Flywheel actual", "Flywheel power".
 *   Configurables tab -> Flywheel: you can also type gains there instead of using the gamepad.
 *
 *   A / Cross            spin ON / OFF
 *   D-pad UP / DOWN      target +/- 50 ticks/s
 *   D-pad LEFT / RIGHT   choose the gain: KV, KS, KP, KI, KD
 *   R1 / L1              selected gain up / down   (hold R2 for 10x bigger steps)
 *   Y / Triangle         selected gain = 0
 *   B / Circle (hold)    GATE OPEN + intake feeds balls (also spins the wheel to the target if it
 *                        isn't spinning yet), to see the speed dip and recovery
 *   X / Square           MEASURE TOP SPEED: full power, no PID -> suggests KV
 *   BACK / Share         toggle BOOST (full power when far below target)
 *
 * Numbers it measures for you:
 *   rise time   how long from "spin" to within tolerance (want < ~1 s)
 *   overshoot   how far above the target it went (want < ~50)
 *   avg error   steady-state error after settling (want ~0 +-20)
 *   lowest      lowest speed while feeding, and how long it took to recover
 */
@TeleOp(name = "TUNE: Flywheel PIDF", group = "Tuning")
public class FlywheelTuner extends RobotOpMode {

    private static final String[] NAMES = { "KV", "KS", "KP", "KI", "KD" };
    private static final double[] STEPS = { 0.000005, 0.005, 0.0002, 0.0001, 0.00002 };

    private int selected = 2;
    private boolean spinning = false, measuringTop = false;
    private double target = 1500;

    // measurements
    private double spinStart = -1, riseTime = Double.NaN, overshoot = 0, avgError = 0;
    private double feedLowest = Double.NaN, feedStart = -1, recoverTime = Double.NaN;
    private double topSpeed = 0;

    @Override
    protected void onInit() {
        telemetry.addLine("Flywheel tuner. Robot stays still. Open Panels -> Graph.");
    }

    @Override
    protected boolean showRobotTelemetry() { return false; }

    @Override
    protected void onLoop() {
        double now = runtime.seconds();
        double vel = robot.flywheel.velocity();

        // ---- controls ----
        if (driver.pressed(Button.A)) {
            spinning = !spinning;
            measuringTop = false;
            resetMeasurements(now);
        }
        if (driver.pressed(Button.DPAD_UP)) { target += 50; resetMeasurements(now); }
        if (driver.pressed(Button.DPAD_DOWN)) { target = Math.max(0, target - 50); resetMeasurements(now); }
        if (driver.pressed(Button.DPAD_RIGHT)) selected = (selected + 1) % NAMES.length;
        if (driver.pressed(Button.DPAD_LEFT)) selected = (selected + NAMES.length - 1) % NAMES.length;
        double step = STEPS[selected] * (driver.down(Button.RIGHT_TRIGGER) ? 10 : 1);
        if (driver.pressed(Button.RIGHT_BUMPER)) setGain(selected, getGain(selected) + step);
        if (driver.pressed(Button.LEFT_BUMPER)) setGain(selected, Math.max(0, getGain(selected) - step));
        if (driver.pressed(Button.Y)) setGain(selected, 0);
        if (driver.pressed(Button.BACK)) Flywheel.USE_BOOST = !Flywheel.USE_BOOST;
        if (driver.pressed(Button.X)) {
            measuringTop = !measuringTop;
            spinning = false;
            topSpeed = 0;
        }

        // ---- commands (the Shooter turns these into flywheel/gate/intake outputs) ----
        robot.shooter.setSpeedOverride(target);
        robot.shooter.setSpinUp(spinning);
        robot.shooter.setManualFire(driver.down(Button.B));   // gate open + feed, any time
        robot.flywheel.setOpenLoopPower(measuringTop ? 1.0 : Double.NaN);

        // ---- measurements ----
        if (spinning) {
            double err = target - vel;
            if (Double.isNaN(riseTime) && Math.abs(err) < Flywheel.AT_SPEED_TOLERANCE) riseTime = now - spinStart;
            if (!Double.isNaN(riseTime)) {
                overshoot = Math.max(overshoot, vel - target);
                if (!driver.down(Button.B)) avgError = avgError * 0.97 + err * 0.03;
            }
            if (driver.pressed(Button.B)) { feedStart = now; feedLowest = vel; recoverTime = Double.NaN; }
            if (driver.down(Button.B)) feedLowest = Math.min(feedLowest, vel);
            if (driver.released(Button.B)) feedStart = now;    // measure recovery after the last ball
            if (feedStart >= 0 && !driver.down(Button.B) && Double.isNaN(recoverTime) && Math.abs(err) < Flywheel.AT_SPEED_TOLERANCE) {
                recoverTime = now - feedStart;
            }
        }
        if (measuringTop) topSpeed = Math.max(topSpeed, vel);

        // ---- screen ----
        telemetry.addLine(measuringTop ? "MEASURING TOP SPEED (full power). X = stop" : spinning ? "SPINNING (A = stop)" : "stopped (A = spin)");
        telemetry.addLine("Hold B / Circle = GATE OPEN + feed balls" + (robot.gate.isOpen() ? "   >> GATE OPEN <<" : ""));
        telemetry.addData("Target / actual", "%.0f / %.0f ticks/s  (%.0f rpm)", target, vel, robot.flywheel.rpm());
        telemetry.addData("Encoder", "%.0f ticks/s  (must be POSITIVE while spinning)", robot.flywheel.velocity());
        if (robot.flywheel.encoderWarning() != null) telemetry.addData("!! Flywheel", robot.flywheel.encoderWarning());
        telemetry.addData("Power", "%.3f  (P %.3f  I %.3f  D %.3f  F %.3f)%s", robot.flywheel.power(),
                robot.flywheel.pid().getP(), robot.flywheel.pid().getI(), robot.flywheel.pid().getD(),
                robot.flywheel.pid().getF(), robot.flywheel.boosting() ? " BOOST" : "");
        telemetry.addLine("");
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addLine((i == selected ? ">> " : "   ") + NAMES[i] + " = " + fmt(getGain(i)));
        }
        telemetry.addData("Boost (BACK)", Flywheel.USE_BOOST ? "ON below -%.0f" : "OFF", Flywheel.BOOST_BELOW);
        telemetry.addLine("");
        telemetry.addData("Rise time", Double.isNaN(riseTime) ? "-" : String.format(Locale.US, "%.2f s", riseTime));
        telemetry.addData("Overshoot", "%.0f ticks/s", overshoot);
        telemetry.addData("Avg error (settled)", "%.0f ticks/s", avgError);
        telemetry.addData("Feed: lowest / recovery", "%s / %s",
                Double.isNaN(feedLowest) ? "-" : String.format(Locale.US, "%.0f", feedLowest),
                Double.isNaN(recoverTime) ? "-" : String.format(Locale.US, "%.2f s", recoverTime));
        if (measuringTop && topSpeed > 0) {
            double perVolt = topSpeed / robot.battery.volts();
            telemetry.addData("Top speed", "%.0f ticks/s at %.2f V = %.0f per volt", topSpeed, robot.battery.volts(), perVolt);
            telemetry.addData("Suggested KV", "%s   (and FULL_POWER_TPS_PER_VOLT = %.0f)", fmt(1.0 / (perVolt * 12.0)), perVolt);
        }
        String paste = String.format(Locale.US, "KV = %s; KS = %s; KP = %s; KI = %s; KD = %s;",
                fmt(Flywheel.KV), fmt(Flywheel.KS), fmt(Flywheel.KP), fmt(Flywheel.KI), fmt(Flywheel.KD));
        telemetry.addLine("Paste into Flywheel.java:");
        telemetry.addLine(paste);
        if (driver.pressed(Button.START)) {
            RobotFiles.write("flywheel_gains.txt", paste);
            RobotLog.ii("FlywheelTuner", paste);
        }
        telemetry.addLine("START/Options = save to robot file /sdcard/FIRST/biobuzz/flywheel_gains.txt");
        telemetry.addData("Battery", "%.2f V (tune above 12.8 V)", robot.battery.volts());
    }

    private void resetMeasurements(double now) {
        spinStart = now;
        riseTime = Double.NaN;
        overshoot = 0;
        avgError = 0;
        feedLowest = Double.NaN;
        recoverTime = Double.NaN;
        feedStart = -1;
    }

    private static double getGain(int i) {
        switch (i) {
            case 0: return Flywheel.KV;
            case 1: return Flywheel.KS;
            case 2: return Flywheel.KP;
            case 3: return Flywheel.KI;
            default: return Flywheel.KD;
        }
    }

    private static void setGain(int i, double v) {
        switch (i) {
            case 0: Flywheel.KV = v; break;
            case 1: Flywheel.KS = v; break;
            case 2: Flywheel.KP = v; break;
            case 3: Flywheel.KI = v; break;
            default: Flywheel.KD = v; break;
        }
    }

    private static String fmt(double v) {
        return String.format(Locale.US, "%.6f", v).replaceAll("0+$", "").replaceAll("\\.$", ".0");
    }

    @Override
    protected void onStop() {
        robot.flywheel.setOpenLoopPower(Double.NaN);
    }
}

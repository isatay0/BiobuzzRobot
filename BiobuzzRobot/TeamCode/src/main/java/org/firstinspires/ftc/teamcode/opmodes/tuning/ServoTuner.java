package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.util.GamepadEx;
import org.firstinspires.ftc.teamcode.util.GamepadEx.Button;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Set;

/**
 * ============================================================================================
 *  TUNE: Servo Positions - find the exact number for every servo position (gate open/closed...).
 * ============================================================================================
 *
 * Works with EVERY servo in the configuration, so it keeps working when you add new servos.
 *
 *   D-pad LEFT / RIGHT   choose the servo
 *   D-pad UP / DOWN      +/- 0.01        R1 / L1   +/- 0.05
 *   X / Square           remember this as position "A"     Y / Triangle   as position "B"
 *
 * A servo does NOT move until you first press UP/DOWN/R1/L1 for it (no sudden jumps at START).
 * Move in small steps near the ends: if the servo buzzes/whines while still, it is pushing against
 * something - back off 0.01-0.02 or it will burn out.
 * Then paste the numbers (e.g. Gate.OPEN / Gate.CLOSED in subsystems/Gate.java).
 */
@TeleOp(name = "TUNE: Servo Positions", group = "Tuning")
public class ServoTuner extends OpMode {

    private final List<String> names = new ArrayList<>();
    private final List<Servo> servos = new ArrayList<>();
    private double[] position;
    private boolean[] active;
    private double[] markA, markB;
    private int selected = 0;
    private final GamepadEx pad = new GamepadEx();

    @Override
    public void init() {
        for (Servo s : hardwareMap.getAll(Servo.class)) {
            Set<String> n = hardwareMap.getNamesOf(s);
            String name = n.isEmpty() ? "servo" + servos.size() : n.iterator().next();
            if (name.equals(RobotConfig.GATE) && s instanceof ServoImplEx) {   // same range as the real code
                ((ServoImplEx) s).setPwmRange(new PwmControl.PwmRange(RobotConfig.GATE_PWM_MIN_US, RobotConfig.GATE_PWM_MAX_US));
            }
            names.add(name);
            servos.add(s);
        }
        int n = servos.size();
        position = new double[n];
        active = new boolean[n];
        markA = new double[n];
        markB = new double[n];
        for (int i = 0; i < n; i++) {
            position[i] = names.get(i).equals(RobotConfig.GATE) ? Gate.CLOSED : 0.5;
            markA[i] = markB[i] = Double.NaN;
        }
        telemetry.addData("Servos found", n);
    }

    @Override
    public void loop() {
        pad.update(gamepad1);
        if (servos.isEmpty()) {
            telemetry.addLine("No servos in the configuration.");
            return;
        }
        int n = servos.size();
        if (pad.pressed(Button.DPAD_RIGHT)) selected = (selected + 1) % n;
        if (pad.pressed(Button.DPAD_LEFT)) selected = (selected + n - 1) % n;

        double change = 0;
        if (pad.pressed(Button.DPAD_UP)) change = 0.01;
        if (pad.pressed(Button.DPAD_DOWN)) change = -0.01;
        if (pad.pressed(Button.RIGHT_BUMPER)) change = 0.05;
        if (pad.pressed(Button.LEFT_BUMPER)) change = -0.05;
        if (change != 0) {
            active[selected] = true;
            position[selected] = Math.max(0, Math.min(1, Math.round((position[selected] + change) * 100) / 100.0));
        }
        if (pad.pressed(Button.X)) markA[selected] = position[selected];
        if (pad.pressed(Button.Y)) markB[selected] = position[selected];

        for (int i = 0; i < n; i++) {
            if (active[i]) servos.get(i).setPosition(position[i]);
        }

        telemetry.addLine("D-pad L/R = servo, UP/DOWN = +-0.01, R1/L1 = +-0.05, X = mark A, Y = mark B");
        for (int i = 0; i < n; i++) {
            telemetry.addLine(String.format(Locale.US, "%s%-12s %.2f %s  A=%s B=%s", i == selected ? ">> " : "   ",
                    names.get(i), position[i], active[i] ? "" : "(not moved yet)",
                    Double.isNaN(markA[i]) ? "-" : String.format(Locale.US, "%.2f", markA[i]),
                    Double.isNaN(markB[i]) ? "-" : String.format(Locale.US, "%.2f", markB[i])));
        }
    }
}

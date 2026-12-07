package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.GamepadEx;
import org.firstinspires.ftc.teamcode.util.GamepadEx.Button;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * A tiny menu on the Driver Hub for choosing Auto options during INIT:
 *   D-pad UP / DOWN    pick a line
 *   D-pad LEFT / RIGHT change it
 *
 * One Auto OpMode + a menu beats 12 nearly-identical Auto OpModes (RED_LEFT_2CYCLE_DELAY3...):
 * one place to fix bugs, and you can adapt to your alliance partner in 10 seconds before a match.
 * Choices are remembered (blackboard) until the Robot Controller app restarts.
 */
public class AutoMenu {

    private static class Option {
        final String name;
        final String[] values;
        int index;

        Option(String name, String[] values, int defaultIndex) {
            this.name = name;
            this.values = values;
            this.index = defaultIndex;
        }
    }

    private final List<Option> options = new ArrayList<>();
    private final String memoryKey;
    private int selected = 0;

    /** @param memoryKey blackboard key prefix, so each Auto remembers its own choices. */
    public AutoMenu(String memoryKey) {
        this.memoryKey = memoryKey;
    }

    /** Add a line. Returns its index (use it with get()). */
    public int add(String name, int defaultIndex, String... values) {
        options.add(new Option(name, values, defaultIndex));
        return options.size() - 1;
    }

    /** Add a number line: min..max in steps. */
    public int addNumber(String name, int min, int max, int step, int defaultValue) {
        List<String> v = new ArrayList<>();
        int def = 0;
        for (int x = min, i = 0; x <= max; x += step, i++) {
            v.add(String.valueOf(x));
            if (x == defaultValue) def = i;
        }
        return add(name, def, v.toArray(new String[0]));
    }

    public void restore(Map<String, Object> blackboard) {
        for (int i = 0; i < options.size(); i++) {
            Object saved = blackboard.get(memoryKey + i);
            if (saved instanceof Integer && (Integer) saved < options.get(i).values.length) options.get(i).index = (Integer) saved;
        }
    }

    public void save(Map<String, Object> blackboard) {
        for (int i = 0; i < options.size(); i++) blackboard.put(memoryKey + i, options.get(i).index);
    }

    public void update(GamepadEx pad) {
        if (options.isEmpty()) return;
        if (pad.pressed(Button.DPAD_UP)) selected = (selected + options.size() - 1) % options.size();
        if (pad.pressed(Button.DPAD_DOWN)) selected = (selected + 1) % options.size();
        Option o = options.get(selected);
        if (pad.pressed(Button.DPAD_RIGHT)) o.index = (o.index + 1) % o.values.length;
        if (pad.pressed(Button.DPAD_LEFT)) o.index = (o.index + o.values.length - 1) % o.values.length;
    }

    public String get(int line) { return options.get(line).values[options.get(line).index]; }

    public int getInt(int line) { return Integer.parseInt(get(line)); }

    public boolean is(int line, String value) { return get(line).equals(value); }

    public void show(Telemetry t) {
        t.addLine("D-pad UP/DOWN = choose line, LEFT/RIGHT = change");
        for (int i = 0; i < options.size(); i++) {
            Option o = options.get(i);
            t.addLine((i == selected ? ">> " : "   ") + o.name + ": " + o.values[o.index]);
        }
    }
}

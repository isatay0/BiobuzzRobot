package org.firstinspires.ftc.teamcode.util;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

/**
 * Numbers for the Panels "Graph" tab (robot Wi-Fi -> http://192.168.43.1:8001).
 *
 *   Graphs.add("Flywheel actual", velocity);   // anywhere during the loop
 *   Graphs.send();                             // once at the end of every loop (RobotOpMode does it)
 *
 * In Panels open "Graph" and tick the values you want to see over time. Seeing a value as a curve
 * is THE way to tune a PID: you can see overshoot, oscillation and slow recovery with your eyes.
 */
public final class Graphs {
    private static final TelemetryManager PANELS = PanelsTelemetry.INSTANCE.getTelemetry();

    private Graphs() {}

    public static void add(String name, double value) {
        PANELS.addData(name, value);
    }

    public static void send() {
        PANELS.update();
    }
}

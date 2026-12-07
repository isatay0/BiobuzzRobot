package org.firstinspires.ftc.teamcode.control;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * ============================================================================================
 *  LOOKUP TABLE (LUT) with linear interpolation.  Read docs/03_LOOKUP_TABLES.md.
 * ============================================================================================
 *
 * Problem: "how fast must the flywheel spin to score from X inches away?"
 * The physics (drag, ball squish, wheel slip, backspin) is too messy to calculate. So we MEASURE:
 * stand at a few distances, find the speed that scores, and write the pairs down:
 *
 *      distance (in):    24     36     48     60     72
 *      speed (ticks/s): 1250   1350   1450   1550   1650
 *
 * Between two measured points we draw a straight line (linear interpolation):
 *      at 42 in -> halfway between 36 and 48 -> halfway between 1350 and 1450 = 1400
 *
 *      y = y0 + (x - x0) * (y1 - y0) / (x1 - x0)
 *
 * Outside the measured range we CLAMP (use the first/last value) instead of guessing. Guessing
 * (extrapolating) past your data is how robots shoot balls over the field wall.
 *
 * Rules for good data:
 *   - x values must be strictly increasing (the class sorts for you).
 *   - More points where the curve bends; fewer where it's straight.
 *   - Record with a CHARGED battery and a tuned flywheel PIDF, otherwise the table is wrong.
 */
public class LookupTable {

    /** Two points closer than this (in x) are treated as the same point (the new one replaces it). */
    public static final double SAME_POINT = 0.5;

    private final List<double[]> points = new ArrayList<>(); // each = {x, y}, sorted by x

    public LookupTable() {}

    public LookupTable(double[] xs, double[] ys) {
        int n = Math.min(xs.length, ys.length);
        for (int i = 0; i < n; i++) put(xs[i], ys[i]);
    }

    /** Add (or replace) a point. Keeps the list sorted by x. */
    public void put(double x, double y) {
        for (int i = 0; i < points.size(); i++) {
            double px = points.get(i)[0];
            if (Math.abs(px - x) < SAME_POINT) {   // same distance -> overwrite
                points.set(i, new double[]{x, y});
                return;
            }
            if (px > x) {                          // insert in the right place
                points.add(i, new double[]{x, y});
                return;
            }
        }
        points.add(new double[]{x, y});
    }

    /** Remove the point closest to x (used by "delete last recorded point"). */
    public boolean removeNear(double x) {
        int best = -1;
        double bestDist = Double.POSITIVE_INFINITY;
        for (int i = 0; i < points.size(); i++) {
            double d = Math.abs(points.get(i)[0] - x);
            if (d < bestDist) { bestDist = d; best = i; }
        }
        if (best < 0) return false;
        points.remove(best);
        return true;
    }

    /** Interpolated y for this x (clamped at both ends). Returns NaN if the table is empty. */
    public double get(double x) {
        int n = points.size();
        if (n == 0) return Double.NaN;
        if (x <= points.get(0)[0]) return points.get(0)[1];
        if (x >= points.get(n - 1)[0]) return points.get(n - 1)[1];
        for (int i = 0; i < n - 1; i++) {
            double[] a = points.get(i), b = points.get(i + 1);
            if (x <= b[0]) {
                double t = (x - a[0]) / (b[0] - a[0]);
                return a[1] + t * (b[1] - a[1]);
            }
        }
        return points.get(n - 1)[1]; // not reachable
    }

    /** true if x is outside the measured range by more than margin (telemetry warning). */
    public boolean outOfRange(double x, double margin) {
        return points.isEmpty() || x < points.get(0)[0] - margin || x > points.get(points.size() - 1)[0] + margin;
    }

    public int size() { return points.size(); }

    public double minX() { return points.isEmpty() ? Double.NaN : points.get(0)[0]; }

    public double maxX() { return points.isEmpty() ? Double.NaN : points.get(points.size() - 1)[0]; }

    public double[] xs() {
        double[] out = new double[points.size()];
        for (int i = 0; i < out.length; i++) out[i] = points.get(i)[0];
        return out;
    }

    public double[] ys() {
        double[] out = new double[points.size()];
        for (int i = 0; i < out.length; i++) out[i] = points.get(i)[1];
        return out;
    }

    /** Ready-to-paste Java, e.g.  LUT_DIST = { 24, 36 };  LUT_VEL = { 1250, 1350 }; */
    public String toJava(String xName, String yName) {
        return "public static double[] " + xName + " = " + arrayString(xs()) + ";\n"
                + "public static double[] " + yName + " = " + arrayString(ys()) + ";";
    }

    public static String arrayString(double[] values) {
        StringBuilder sb = new StringBuilder("{ ");
        for (int i = 0; i < values.length; i++) {
            if (i > 0) sb.append(", ");
            sb.append(String.format(Locale.US, "%.0f", values[i]));
        }
        return sb.append(" }").toString();
    }

    /**
     * Static helper: interpolate straight from two arrays (what the Targeting class uses with the
     * Panels-editable arrays). xs must be increasing. Clamped at both ends.
     */
    public static double interpolate(double[] xs, double[] ys, double x) {
        int n = Math.min(xs.length, ys.length);
        if (n == 0) return Double.NaN;
        if (x <= xs[0]) return ys[0];
        if (x >= xs[n - 1]) return ys[n - 1];
        int i = 0;
        while (i < n - 2 && xs[i + 1] < x) i++;
        double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
        return ys[i] + t * (ys[i + 1] - ys[i]);
    }
}

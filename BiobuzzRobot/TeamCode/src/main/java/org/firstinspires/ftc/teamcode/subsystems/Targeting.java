package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.FieldConstants;
import org.firstinspires.ftc.teamcode.control.HeadingController;
import org.firstinspires.ftc.teamcode.control.LookupTable;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Graphs;

import java.util.Locale;

/**
 * ============================================================================================
 *  TARGETING - "where is the target, which way do I face, how fast do I spin?" (pure math)
 * ============================================================================================
 *
 * No hardware here. Every loop it takes the robot pose (from odometry) and computes:
 *
 *   1. WHICH CELL to aim at (automatic by field half, or forced by the driver).
 *   2. AIM HEADING: the field heading that points the shooter at the cell:
 *          aim = atan2(cellY - robotY, cellX - robotX)      (+180 deg if the shooter faces backward)
 *   3. DISTANCE from the shooter (not the robot center!) to the cell.
 *   4. FLYWHEEL SPEED from the lookup table: speed = LUT(distance) + driver trim.
 *
 * This is "shooting from anywhere": drive wherever, the robot knows the distance and picks the
 * speed. The LUT is filled with "TUNE: Shot LUT Finder" (docs/03_LOOKUP_TABLES.md).
 */
@Configurable
public class Targeting {

    // ---- Lookup table: distance (inches, shooter -> cell) -> flywheel speed (ticks/s). ----
    // MEASURED 2026-12-17 (one flywheel motor, battery 13.5 -> 12.8 V, cell 1 at 58, 54).
    // Robot-center spots (45.3, 53.1, 68.9 in from the cell) minus the 9.85 in shooter offset.
    // Each speed sits inside the range that scored 3 in a row from that spot:
    //   45.3 in: 1500-1700    53.1 in: 1500-1600    68.9 in: 1550-1650
    // Spots 31.6, 38.5 and 76.2 in (and 62.3 in from x 120, y 48) could not score at all.
    // LUT_DIST must be increasing, and both arrays the same length.
    public static double[] LUT_DIST = { 35.4, 43.2, 59.0 };
    public static double[] LUT_VEL  = { 1575, 1575, 1600 };

    // ---- Shooter geometry ----
    public static boolean SHOOTER_FACES_FORWARD = true; // false if balls leave out of the robot's BACK
    // Where the ball leaves, measured from the robot center along the robot's forward axis (inches).
    // Positive = in front of the center. Used for the distance -> LUT.
    public static double SHOOTER_OFFSET_FORWARD = 9.85;   // measured 2026-12-17

    public enum CellChoice { AUTO, CELL_1, CELL_2 }

    private CellChoice choice = CellChoice.AUTO;
    private int autoCell = 0;          // 0 = not chosen yet
    private double trim = 0;           // driver speed trim (ticks/s)
    private LookupTable overrideTable = null; // LUT Finder uses its own live table

    // ---- results of the last update ----
    private int cell = 1;
    private Pose cellPoint = new Pose(0, 0);
    private double aimHeading = 0, distance = 0, lutSpeed = 0;

    /** Call every loop with the latest pose. */
    public void update(Pose robot, Alliance alliance) {
        // ---- 1. which cell (decided in RED coordinates so blue behaves the same) ----
        Pose red = alliance.convert(robot);    // converting twice gives back the original
        if (autoCell == 0) {
            autoCell = red.y() < 72 ? 1 : 2;
        } else if (autoCell == 1 && red.y() > FieldConstants.SWITCH_TO_CELL_2_Y) {
            autoCell = 2;
        } else if (autoCell == 2 && red.y() < FieldConstants.SWITCH_TO_CELL_1_Y) {
            autoCell = 1;
        }
        cell = choice == CellChoice.CELL_1 ? 1 : choice == CellChoice.CELL_2 ? 2 : autoCell;
        cellPoint = FieldConstants.cell(alliance, cell);

        // ---- 2. aim heading ----
        aimHeading = aimHeadingFrom(robot.x(), robot.y(), cellPoint);

        // ---- 3. distance from the shooter exit to the cell ----
        double h = robot.heading();
        double sx = robot.x() + SHOOTER_OFFSET_FORWARD * Math.cos(h);
        double sy = robot.y() + SHOOTER_OFFSET_FORWARD * Math.sin(h);
        distance = Math.hypot(cellPoint.x() - sx, cellPoint.y() - sy);

        // ---- 4. flywheel speed from the LUT ----
        double base = overrideTable != null && overrideTable.size() > 0
                ? overrideTable.get(distance)
                : LookupTable.interpolate(LUT_DIST, LUT_VEL, distance);
        lutSpeed = Double.isNaN(base) ? 0 : base + trim;

        Graphs.add("Distance to cell", distance);
    }

    /** Heading (radians) the robot must face at (x, y) to shoot at 'target'. */
    public static double aimHeadingFrom(double x, double y, Pose target) {
        double toTarget = Math.atan2(target.y() - y, target.x() - x);
        return HeadingController.wrapRadians(SHOOTER_FACES_FORWARD ? toTarget : toTarget + Math.PI);
    }

    // ---- driver controls ----
    public void setCellChoice(CellChoice c) { choice = c; }

    public CellChoice cellChoice() { return choice; }

    public void nextCellChoice() {
        choice = CellChoice.values()[(choice.ordinal() + 1) % CellChoice.values().length];
    }

    public void addTrim(double ticksPerSecond) { trim = Math.max(-500, Math.min(500, trim + ticksPerSecond)); }

    public void resetTrim() { trim = 0; }

    public double trim() { return trim; }

    /** LUT Finder only: use this live table instead of LUT_DIST / LUT_VEL. null = normal. */
    public void setOverrideTable(LookupTable table) { overrideTable = table; }

    // ---- results ----
    public double aimHeading() { return aimHeading; }

    public double distance() { return distance; }

    /** LUT speed + trim for the current distance (ticks/s). */
    public double lutSpeed() { return lutSpeed; }

    public int cell() { return cell; }

    public Pose cellPoint() { return cellPoint; }

    /** true if we are farther/closer than any point we measured (the speed is a clamp, not data). */
    public boolean outsideMeasuredRange() {
        if (overrideTable != null && overrideTable.size() > 0) return overrideTable.outOfRange(distance, 6);
        return LUT_DIST.length == 0 || distance < LUT_DIST[0] - 6 || distance > LUT_DIST[LUT_DIST.length - 1] + 6;
    }

    /** "IN RANGE", or how far to move to get into the range we can score from. */
    public String rangeText() {
        double[] d = overrideTable != null && overrideTable.size() > 0 ? null : LUT_DIST;
        if (d == null) return outsideMeasuredRange() ? "outside the recorded points" : "IN RANGE";
        if (d.length == 0) return "no shooting table";
        if (distance < d[0] - 3) return String.format(Locale.US, "TOO CLOSE: back up %.0f in", d[0] - distance);
        if (distance > d[d.length - 1] + 3) return String.format(Locale.US, "TOO FAR: move %.0f in closer", distance - d[d.length - 1]);
        return "IN RANGE";
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Target", String.format(Locale.US, "cell %d (%s)  %.0f in  aim %.0f deg  speed %.0f%s",
                cell, choice, distance, Math.toDegrees(aimHeading), lutSpeed,
                trim != 0 ? String.format(Locale.US, " (trim %+.0f)", trim) : ""));
        t.addData("RANGE", rangeText());
    }
}

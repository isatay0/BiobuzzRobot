package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * ============================================================================================
 *  FIELD POSITIONS - every place on the field that our code drives to or aims at.
 * ============================================================================================
 *
 * COORDINATES (Pedro Pathing):
 *   - The field is 144 x 144 inches. (0, 0) is a field corner.
 *   - Headings in DEGREES here (converted to radians by Alliance.pose()). 0 deg = facing +x,
 *     90 deg = facing +y, counter-clockwise is positive.
 *   - Everything is written for the RED alliance. BLUE is computed automatically using SYMMETRY.
 *   - Picture: https://visualizer.pedropathing.com  (draw paths there, copy the numbers here).
 *
 * !!! THESE ARE STARTING GUESSES !!!
 * They come from another BIOBUZZ team's field measurements (same Pedro coordinate system). Before
 * trusting them, check every one on a real field with "TUNE: Pose Recorder": put the robot where
 * you want it, press A, and it prints the exact numbers to paste here.
 *
 * Every value is public static (not final) and the class is @Configurable, so you can nudge a
 * position live in Panels (http://192.168.43.1:8001) and re-run the Auto without redeploying.
 * Copy good values back into this file - Panels changes are lost when the app restarts.
 */
@Configurable
public class FieldConstants {

    /** How the BLUE half relates to the RED half. Check it against the field drawing in the manual. */
    public enum Symmetry {
        ROTATE_180,          // blue = red turned 180 deg around the field center (x->144-x, y->144-y)
        MIRROR_LEFT_RIGHT,   // blue = red mirrored across the line x = 72   (x -> 144 - x)
        MIRROR_FRONT_BACK    // blue = red mirrored across the line y = 72   (y -> 144 - y)
    }

    public static Symmetry SYMMETRY = Symmetry.ROTATE_180;
    public static final double FIELD_SIZE = 144;

    // ---- Field-centric driving: the field heading that is "stick forward" for a RED driver. ----
    // Red drivers stand at the x = 0 wall and look toward +x -> 0 deg. Blue is mirrored for you.
    public static double RED_DRIVER_FORWARD_DEG = 0;

    // ---- HIVE CELL aim points (where the ball should go), RED. ----
    // The HIVE has two CELLs; only the one pointing UP can be scored to tip it, and the hive flips
    // after a tip. Targeting.java picks a cell automatically by robot position (or the driver picks).
    public static double CELL_1_X = 58, CELL_1_Y = 54;   // cell on the audience half (y < 72)
    public static double CELL_2_X = 58, CELL_2_Y = 90;   // cell on the rear half    (y > 72)
    // Automatic choice with a "dead band" so it can't flicker when you drive along y = 72:
    public static double SWITCH_TO_CELL_2_Y = 82;  // aiming cell 1 -> switch to cell 2 above this y
    public static double SWITCH_TO_CELL_1_Y = 62;  // aiming cell 2 -> switch to cell 1 below this y

    // ---- Auto starting positions (robot CENTER), RED. ----
    // START 1 = the SCORING autos ("AUTO RED/BLUE: score"). START 2 = the PARK-only autos.
    public static double START_1_X = 55.912, START_1_Y = 8.287, START_1_H = 90;      // audience wall
    public static double START_2_X = 32.361, START_2_Y = 133.281, START_2_H = -90;   // rear wall

    // ---- Shooting spots, RED. The heading is NOT stored: it is computed to face the cell. ----
    public static double SHOOT_1_X = 36, SHOOT_1_Y = 30;      // audience half -> shoots cell 1
    public static double SHOOT_2_X = 46.1, SHOOT_2_Y = 116.5; // rear half     -> shoots cell 2

    // ---- FLOWERS (pickups), RED: the scoring auto drives to APPROACH, then intakes slowly to END.
    // Flower 1 = the first one the auto collects, flower 2 = the second. TODO measure both with
    // "TUNE: Pose Recorder" (these are another team's numbers). ----
    public static double FLOWER_1_APPROACH_X = 16.5, FLOWER_1_APPROACH_Y = 11.7;
    public static double FLOWER_1_END_X = 8.4, FLOWER_1_END_Y = 9.1;
    public static double FLOWER_2_APPROACH_X = 19.5, FLOWER_2_APPROACH_Y = 47.5;
    public static double FLOWER_2_END_X = 11.9, FLOWER_2_END_Y = 47.4;

    // ---- Park in our LOADING ZONE (AUTO PARK = 5 pts, LEAVE = 3 pts). RED. ----
    public static double PARK_X = 12.7, PARK_Y = 96.2, PARK_H = 90;

    // ---- TeleOp start spot (no Auto before it): robot CENTER on this tile corner, facing 90 deg. ----
    public static double RESET_X = 24, RESET_Y = 24, RESET_H = 90;

    // ---- TeleOp TRIANGLE (hold) = "the robot is pushed into OUR FIELD CORNER". RED corner is
    // (0, 0): back against the audience wall, side against our alliance wall, facing +y (90 deg).
    // Robot CENTER = half the robot's width / length from the walls. TODO set these to your robot's
    // real size (inches) or check with "TUNE: Pose Recorder". Blue = the mirrored corner. ----
    public static double CORNER_X = 9, CORNER_Y = 9, CORNER_H = 90;

    // ===================================================================== helpers ==========

    public static Pose start(Alliance a, int which) {
        return which == 2 ? a.pose(START_2_X, START_2_Y, START_2_H) : a.pose(START_1_X, START_1_Y, START_1_H);
    }

    /** Shooting spot (x, y only; the heading is aimed at the cell by Targeting). */
    public static Pose shootSpot(Alliance a, int which) {
        return which == 2 ? a.point(SHOOT_2_X, SHOOT_2_Y) : a.point(SHOOT_1_X, SHOOT_1_Y);
    }

    /** The shooting spot closest to where the robot is now. */
    public static int nearestShootSpot(Alliance a, Pose robot) {
        return robot.distance(shootSpot(a, 1)) <= robot.distance(shootSpot(a, 2)) ? 1 : 2;
    }

    public static Pose flowerApproach(Alliance a, int which) {
        return which == 2 ? a.point(FLOWER_2_APPROACH_X, FLOWER_2_APPROACH_Y)
                          : a.point(FLOWER_1_APPROACH_X, FLOWER_1_APPROACH_Y);
    }

    public static Pose flowerEnd(Alliance a, int which) {
        return which == 2 ? a.point(FLOWER_2_END_X, FLOWER_2_END_Y)
                          : a.point(FLOWER_1_END_X, FLOWER_1_END_Y);
    }

    /** Where the SCORING auto starts. */
    public static Pose scoreStart(Alliance a) { return start(a, 1); }

    /** Where the PARK-only auto starts. */
    public static Pose parkStart(Alliance a) { return start(a, 2); }

    public static Pose park(Alliance a) { return a.pose(PARK_X, PARK_Y, PARK_H); }

    public static Pose resetPose(Alliance a) { return a.pose(RESET_X, RESET_Y, RESET_H); }

    /** Robot pushed into our field corner (TeleOp TRIANGLE). */
    public static Pose cornerPose(Alliance a) { return a.pose(CORNER_X, CORNER_Y, CORNER_H); }

    public static Pose cell(Alliance a, int which) {
        return which == 2 ? a.point(CELL_2_X, CELL_2_Y) : a.point(CELL_1_X, CELL_1_Y);
    }

    /** Field heading (radians) that is "stick forward" for this alliance's driver. */
    public static double driverForward(Alliance a) {
        return a.heading(Math.toRadians(RED_DRIVER_FORWARD_DEG));
    }
}

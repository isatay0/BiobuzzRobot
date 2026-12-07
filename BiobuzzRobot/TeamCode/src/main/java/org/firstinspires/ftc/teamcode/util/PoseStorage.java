package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

import java.util.Map;

/**
 * Auto -> TeleOp handoff: "where did Autonomous leave the robot, and which alliance were we?"
 *
 * Uses the SDK "blackboard": a Map that survives from one OpMode to the next (until the Robot
 * Controller app restarts). Auto saves the pose every loop; TeleOp reads it in init. That's how
 * TeleOp knows where the robot is for field-centric driving and auto-aim without re-measuring.
 *
 * A saved pose older than MAX_AGE_SEC is ignored (it's from some earlier test, not this match).
 */
public final class PoseStorage {
    private PoseStorage() {}

    public static double MAX_AGE_SEC = 120;

    private static final String KEY_X = "biobuzz.x", KEY_Y = "biobuzz.y", KEY_H = "biobuzz.h";
    private static final String KEY_ALLIANCE = "biobuzz.alliance", KEY_TIME = "biobuzz.time";

    public static void save(Map<String, Object> blackboard, Pose pose, Alliance alliance) {
        if (pose == null) return;
        blackboard.put(KEY_X, pose.x());
        blackboard.put(KEY_Y, pose.y());
        blackboard.put(KEY_H, pose.heading());
        blackboard.put(KEY_ALLIANCE, alliance.name());
        blackboard.put(KEY_TIME, System.currentTimeMillis());
    }

    /** The saved pose, or null if there is none or it is too old. */
    public static Pose load(Map<String, Object> blackboard) {
        Object x = blackboard.get(KEY_X), y = blackboard.get(KEY_Y), h = blackboard.get(KEY_H);
        if (!(x instanceof Double) || !(y instanceof Double) || !(h instanceof Double)) return null;
        if (ageSeconds(blackboard) > MAX_AGE_SEC) return null;
        return new Pose((Double) x, (Double) y, (Double) h);
    }

    /** The saved alliance, or the fallback. (Alliance is kept even when the pose is too old.) */
    public static Alliance loadAlliance(Map<String, Object> blackboard, Alliance fallback) {
        Object a = blackboard.get(KEY_ALLIANCE);
        if (a instanceof String) {
            try { return Alliance.valueOf((String) a); } catch (IllegalArgumentException ignored) { }
        }
        return fallback;
    }

    public static double ageSeconds(Map<String, Object> blackboard) {
        Object t = blackboard.get(KEY_TIME);
        return t instanceof Long ? (System.currentTimeMillis() - (Long) t) / 1000.0 : Double.POSITIVE_INFINITY;
    }

    public static void clear(Map<String, Object> blackboard) {
        blackboard.remove(KEY_X);
        blackboard.remove(KEY_Y);
        blackboard.remove(KEY_H);
        blackboard.remove(KEY_TIME);
    }
}
